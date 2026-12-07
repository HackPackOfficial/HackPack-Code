USB SAFE shutdown/display patch (based on BLSTR-006_FinalRelease_ 1418_20261113.rar)

Power.cpp changes:
- On long-press shutdown: release HOLD_PIN and set batteryWakeMode false.
- Wait 1000 ms for USB power handoff and reinitialize OLED with initOLED().
- Immediately draw normal USB SAFE screen with drawOLED() + display.display().
- Require a released D8 wake button before USB mode accepts a new wake press, preventing re-latching from the previous long press.

NOTE: This is a software robustness patch, not a confirmed hardware fix. Partial text could mean a 5 V power droop or I2C failure during USB handoff; inspect 5 V and OLED VCC with a scope if the problem persists.

Changes are not hardware-tested or compiled. Disconnect flywheel motors when testing power transitions.
