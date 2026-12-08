#include "remote_scpi.hpp"
#include "relay_channel.hpp"
#include "esp_crt_bundle.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_transport_ssl.h"
#include "esp_transport_ws.h"
#include "http_parser.h"
#include "nvs.h"
#include <cstdio>
#include <memory>
#include <new>
#include <string_view>

namespace openosc::companion {
namespace {
using namespace std::literals;
constexpr auto Owner = Bridge::Owner::Relay;
constexpr char Namespace[] = "osc_remote", Key[] = "relay";
constexpr char Subprotocol[] = "openosc.scpi.v1";
constexpr int ConnectMs = 5000, IoMs = 1500;
constexpr uint32_t PingMs = 25000, LivenessMs = 75000;
constexpr uint32_t RetryMs = 2000, MaxRetryMs = 60000;

uint32_t milliseconds() { return esp_timer_get_time() / 1000; }

struct Endpoint {
    char host[sizeof(RemoteSettings::url)]{};
    const char *path = nullptr;
    uint16_t port = 443;

    bool parse(const char (&url)[sizeof(RemoteSettings::url)]) {
        const auto *end = static_cast<const char *>(std::memchr(url, 0, sizeof url));
        if (!end || std::string_view(url, end - url).substr(0, 6) != "wss://"sv) return false;
        for (const char *p = url; p != end; ++p) {
            if (*p < '!' || *p > '~' || *p == '\\' || *p == '?' || *p == '#') return false;
        }
        http_parser_url parsed{};
        if (http_parser_parse_url(url, end - url, 0, &parsed) ||
            !(parsed.field_set & (1u << UF_HOST)) || !(parsed.field_set & (1u << UF_PATH)) ||
            (parsed.field_set & ((1u << UF_USERINFO) | (1u << UF_QUERY) | (1u << UF_FRAGMENT)))) return false;
        const auto &name = parsed.field_data[UF_HOST];
        const auto *authority = url + sizeof("wss://") - 1;
        if (url + name.off != authority) return false; // DNS name or IPv4 literal.
        std::memcpy(host, authority, name.len);
        path = url + parsed.field_data[UF_PATH].off;
        if (parsed.field_set & (1u << UF_PORT)) port = parsed.port;
        return port != 0;
    }
};

class Socket {
public:
    Socket() = default;
    Socket(const Socket &) = delete;
    Socket &operator=(const Socket &) = delete;
    ~Socket() {
        if (ws_) esp_transport_destroy(ws_);
        if (tls_) esp_transport_destroy(tls_);
    }

    bool connect(const RemoteSettings &settings) {
        Endpoint endpoint;
        if (!endpoint.parse(settings.url)) return false;
        tls_ = esp_transport_ssl_init();
        if (!tls_) return false;
        esp_transport_ssl_crt_bundle_attach(tls_, esp_crt_bundle_attach);
        ws_ = esp_transport_ws_init(tls_);
        if (!ws_) return false;
        char auth[sizeof settings.token + sizeof("Bearer ")];
        std::snprintf(auth, sizeof auth, "Bearer %s", settings.token);
        esp_transport_ws_config_t config{};
        config.ws_path = endpoint.path;
        config.sub_protocol = Subprotocol;
        config.auth = auth;
        config.propagate_control_frames = true;
        // The IDF transport can log the complete Upgrade request, including Authorization.
        esp_log_level_set("transport_ws", ESP_LOG_NONE);
        return esp_transport_ws_set_config(ws_, &config) == ESP_OK &&
               esp_transport_connect(ws_, endpoint.host, endpoint.port, ConnectMs) == 0 &&
               esp_transport_ws_get_upgrade_request_status(ws_) == 101;
    }

    bool text(std::string_view text) {
        char payload[8];
        if (text.size() > sizeof payload) return false;
        std::memcpy(payload, text.data(), text.size());
        return send(WS_TRANSPORT_OPCODES_TEXT, payload, text.size());
    }
    bool send(ws_transport_opcodes_t opcode, char *payload, int size) {
        return esp_transport_ws_send_raw(ws_, ws_transport_opcodes_t(opcode | WS_TRANSPORT_OPCODES_FIN),
                                         payload, size, IoMs) == size;
    }

    bool read(int waitMs) {
        opcode = WS_TRANSPORT_OPCODES_NONE;
        size = 0;
        const int available = esp_transport_poll_read(ws_, waitMs);
        if (available <= 0) return available == 0;
        int got = esp_transport_read(ws_, data, sizeof data, IoMs);
        if (got < 0) return false;
        opcode = esp_transport_ws_get_read_opcode(ws_);
        if (opcode == WS_TRANSPORT_OPCODES_NONE) return true;
        size = esp_transport_ws_get_read_payload_len(ws_);
        // IDF discards the remaining length on a payload timeout. A retry would read a new header.
        if ((!got && size) || !esp_transport_ws_get_fin_flag(ws_) || size < got || size > int(sizeof data) ||
            ((opcode & WS_TRANSPORT_OPCODES_CLOSE) && size > 125)) return false;
        const auto start = milliseconds();
        while (got < size) {
            const auto elapsed = milliseconds() - start;
            if (elapsed >= IoMs) return false;
            const int count = esp_transport_read(ws_, data + got, size - got, IoMs - elapsed);
            if (count <= 0) return false;
            got += count;
        }
        return true;
    }

    char data[RelayChannel::Chunk];
    int size = 0;
    ws_transport_opcodes_t opcode = WS_TRANSPORT_OPCODES_NONE;

private:
    esp_transport_handle_t tls_ = nullptr, ws_ = nullptr;
};
}

bool RemoteSettings::valid() const {
    Endpoint endpoint;
    const auto *end = static_cast<const char *>(std::memchr(token, 0, sizeof token));
    if (!end || end - token < 32 || !endpoint.parse(url)) return false;
    for (const char *p = token; p != end; ++p) {
        const auto c = *p;
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-' || c == '_'))
            return false;
    }
    return true;
}

void RemoteScpi::initialize() {
    nvs_handle_t nvs;
    if (nvs_open(Namespace, NVS_READONLY, &nvs) != ESP_OK) return;
    RemoteSettings settings;
    size_t size = sizeof settings;
    if (nvs_get_blob(nvs, Key, &settings, &size) == ESP_OK && size == sizeof settings && settings.valid()) {
        settings_ = settings;
        enabled_ = true;
    }
    nvs_close(nvs);
}

bool RemoteScpi::configure(const RemoteSettings &settings) {
    const bool enabled = *settings.url;
    if (enabled && !settings.valid()) return false;
    nvs_handle_t nvs;
    if (nvs_open(Namespace, NVS_READWRITE, &nvs) != ESP_OK) return false;
    const auto result = enabled ? nvs_set_blob(nvs, Key, &settings, sizeof settings) : nvs_erase_key(nvs, Key);
    const bool saved = result == ESP_ERR_NVS_NOT_FOUND || (result == ESP_OK && nvs_commit(nvs) == ESP_OK);
    nvs_close(nvs);
    if (!saved) return false;
    xSemaphoreTake(mutex_, portMAX_DELAY);
    settings_ = settings;
    enabled_ = enabled;
    ++revision_;
    xSemaphoreGive(mutex_);
    return true;
}

void RemoteScpi::poll(bool allowed) {
    if (allowed != allowed_.load()) {
        allowed_.store(allowed);
        if (!allowed) {
            ++revision_;
            bridge_.close(Owner);
        }
    }
    if (allowed && !task_) {
        const auto now = milliseconds();
        if (now - taskAttemptAt_ < RetryMs) return;
        taskAttemptAt_ = now;
        if (xTaskCreate(runTask, "remote_scpi", 6144, this, tskIDLE_PRIORITY + 1, &task_) != pdPASS)
            ESP_LOGW("remote_scpi", "Could not start the relay task");
    }
}

void RemoteScpi::runTask(void *context) { static_cast<RemoteScpi *>(context)->run(); }

void RemoteScpi::run() {
    uint32_t retry = RetryMs;
    for (;;) {
        if (!enabled() || !allowed_.load()) {
            retry = RetryMs;
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }
        xSemaphoreTake(mutex_, portMAX_DELAY);
        const auto settings = settings_;
        const auto revision = revision_.load();
        xSemaphoreGive(mutex_);
        const auto started = milliseconds();
        if (*settings.url && current(revision)) connect(settings, revision);
        connected_ = false;
        if (milliseconds() - started >= PingMs) retry = RetryMs;
        const auto wait = retry - (esp_random() % (retry / 4));
        const auto failedAt = milliseconds();
        while (current(revision) && milliseconds() - failedAt < wait) vTaskDelay(pdMS_TO_TICKS(200));
        retry = current(revision) ? std::min(retry * 2, MaxRetryMs) : RetryMs;
    }
}

void RemoteScpi::connect(const RemoteSettings &settings, unsigned revision) {
    // Off the task's stack, which the TLS handshake needs.
    struct Connection {
        explicit Connection(Bridge &bridge) : session(bridge) {}
        Socket socket;
        RelayChannel session;
    };
    const std::unique_ptr<Connection> connection(new (std::nothrow) Connection(bridge_));
    if (!connection) return;
    auto &socket = connection->socket;
    auto &session = connection->session;
    if (!socket.connect(settings) || !current(revision) || !socket.text("hello")) return;
    connected_ = true;
    const auto reply = [&socket](RelayChannel::Reply reply) {
        return reply == RelayChannel::Reply::None ||
               (reply != RelayChannel::Reply::Fail && socket.text(RelayChannel::text(reply)));
    };
    auto *const data = reinterpret_cast<uint8_t *>(socket.data);
    auto pingAt = milliseconds(), receivedAt = pingAt;
    while (current(revision)) {
        const auto now = milliseconds();
        if (!reply(session.update(now)) || now - receivedAt >= LivenessMs) return;
        if (now - pingAt >= PingMs) {
            char ping[] = "osc";
            if (!socket.send(WS_TRANSPORT_OPCODES_PING, ping, sizeof ping - 1)) return;
            pingAt = now;
        }
        if (const auto bytes = session.output(data)) {
            if (!socket.send(WS_TRANSPORT_OPCODES_BINARY, socket.data, bytes)) return;
            session.sent(bytes, now);
        }
        // Input waiting for the bridge: leave the next message in TCP until it fits.
        if (!session.reading()) {
            vTaskDelay(pdMS_TO_TICKS(4));
            continue;
        }
        if (!socket.read(session.phase() == RelayChannel::Phase::Idle ? 150 : 4) || !current(revision)) return;
        if (socket.opcode == WS_TRANSPORT_OPCODES_NONE) continue;
        receivedAt = milliseconds();
        switch (socket.opcode) {
        case WS_TRANSPORT_OPCODES_CLOSE:
            socket.send(WS_TRANSPORT_OPCODES_CLOSE, socket.data, socket.size);
            return;
        case WS_TRANSPORT_OPCODES_PING:
            if (!socket.send(WS_TRANSPORT_OPCODES_PONG, socket.data, socket.size)) return;
            break;
        case WS_TRANSPORT_OPCODES_PONG: break;
        case WS_TRANSPORT_OPCODES_TEXT:
            if (!reply(session.control(std::string_view(socket.data, socket.size), receivedAt))) return;
            break;
        case WS_TRANSPORT_OPCODES_BINARY:
            if (!reply(session.receive(data, socket.size, receivedAt))) return;
            break;
        default: return;
        }
    }
}
}
