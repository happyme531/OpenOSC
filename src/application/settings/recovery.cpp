#include "openosc/application/controller.hpp"
#include "openosc/platform/recovery_request.hpp"

namespace openosc {
void ApplicationController::recoveryFromSettings(uint32_t) {
    if (!RecoveryRequest::available()) return;
    if (recoveryPending_ || shutdownSequence_.active()) return; // Keep an accepted SCPI request through the handoff.
    recoveryInstall_[0] = 0;
    confirmShutdown(ShutdownAction::Recovery);
}
void ApplicationController::serviceRecovery(uint32_t now) {
    if (!recoveryPending_ || int32_t(now-recoveryAt_)<0) return;
    recoveryPending_=false;
    confirmAction_=ShutdownAction::Recovery; requestShutdown(now);
}
} // namespace openosc
