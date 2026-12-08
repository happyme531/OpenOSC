"""Stop a Panel build early when the staged OpenOSC Panel bundle is missing."""

from pathlib import Path

Import("env")  # noqa: F821  # pylint: disable=undefined-variable

bundle = Path(env.subst("$PROJECT_DIR"), env.GetProjectOption("custom_panel_bundle")).resolve()  # noqa: F821
if not env.IsCleanTarget() and not bundle.is_file():  # noqa: F821
    print(
        f"Error: OpenOSC Panel bundle not found at {bundle}\n"
        "Run `python3 scripts/build_firmware.py --esp32-only --panel` from the repository root to download "
        "the official OpenOSC Panel release and build the ESP32-C3 and ESP32-S3 images."
    )
    env.Exit(1)  # noqa: F821
