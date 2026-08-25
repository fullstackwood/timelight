# TimeLight

Firmware and Home Assistant configuration for controlling the **TimeLight kinetic sculpture**.

For more information about the project, see the build video:

https://youtu.be/D6EAjrEmDDo

---

## ESP32 Firmware

The firmware is compiled and uploaded using the Arduino IDE.

### Arduino IDE Settings

| Setting | Value |
|---|---|
| Board | ESP32 Dev Module |
| Partition Scheme | Huge APP |

---

## Home Assistant

The project includes Home Assistant configuration for controlling the TimeLight and safely switching its mains power.

### `ha_poweroff.yaml`

Contains the TimeLight safe power-off script.

Add this in:

**Settings → Automations & Scenes → Scripts**

The script coordinates the shutdown sequence before mains power is removed.

### `ha_dashboard.yaml`

Contains the Home Assistant dashboard configuration.

Add this in:

**Settings → Dashboards**

The dashboard provides the TimeLight controls, operating status, automatic cycle controls, lighting effects, and logical power control.

---

## Files

| File | Description |
|---|---|
| `ha_poweroff.yaml` | Home Assistant safe power-off script |
| `ha_dashboard.yaml` | Home Assistant TimeLight dashboard |
| ESP32 firmware | Main TimeLight controller firmware |

---

## Credits

Code and Home Assistant configuration were developed with assistance from ChatGPT.