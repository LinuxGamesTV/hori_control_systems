# This is a Beta Linux Kernel driver (for kernels 6.12 or higher) for the Hori Force Feedback Truck Control System.

All three pedals work now: Gas, brake and clutch.
Force Feedback works now: the wheel's own effect engine is used, so all Linux force feedback effects are supported (constant, ramp, sine/square/triangle/sawtooth, spring, damper, inertia, friction), plus gain and autocenter. The protocol notes are in `hid-hori.c`. Games using SDL might need the environment variable `SDL_JOYSTICK_WHEEL_DEVICES=0x0f0d/0x017a` to recognize the wheel. If forces feel mirrored in a game, load the module with `invert_ff=1`.

The wheel settings and the Keymapping from the HORI Device Manager (Windows) can be changed from Linux with the new [_Hori Control Systems Manager_](https://github.com/LinuxGamesTV/hori_control_systems_manager) The App manages Hori steering wheels on Linux using the features provided by the loaded module. 


<p align="center">
  <img src="https://github.com/LinuxGamesTV/hori_control_systems_manager/blob/master/data/hori_control_system_manager-readme.png">
</p>

You can use the terminal, too: they appear as files in the wheel's sysfs directory and are saved on the wheel, like Device Manager does:

| File | Values | Device Manager setting |
|---|---|---|
| `range` | 180-1800 in 90 degree steps, `0` = Game Setting | Steering Output Range |
| `wheel_deadzone` | -3..3 | Dead Zone |
| `wheel_sensitivity` | -3..3 | Sensitivity |
| `throttle_sensitivity`, `brake_sensitivity`, `clutch_sensitivity` | -3..3 | Pedal Sensitivity |
| `ffb_strength` | 1-10 | Force Feedback Adjustment |
| `ffb_vibration` | -2..2 | Vibration (scales high frequency force feedback, e.g. engine rumble) |
| `stick_level` | 0-3 | Analog Stick and D-pad |
| `swap` |auto, on, off | Switch Axis from Linux native to Wine/Proton  config |
| `keymap` |btn, key, mod | keymap config |
| `virtual_mouse` | 1 , 0 | on off |
| `invert_axes` | 0xe0 (x:0 y:0 z:0 rx:0 ry:0 rz:1 throttle:1 brake:1) | Invert Clutch (rz), Brake (brake) and Throttle (throttle) |

```shell
W=$(ls -d /sys/bus/hid/drivers/hid-hori-control-systems/0003:0F0D:017A.*)
cat $W/range
echo 900 | sudo tee $W/range
```
To change in Wine/Proton mode open a terminal and type:  `echo on > /sys/bus/hid/drivers/hid-hori-control-systems/*0F0D:017A*/swap`, to switch in native mode: `echo off > /sys/bus/hid/drivers/hid-hori-control-systems/*0F0D:017A*/swap` and automatic mode: `echo auto > /sys/bus/hid/drivers/hid-hori-control-systems/*0F0D:017A*/swap`.  

To invert Throttle type:  `echo "throttle 1" > /sys/bus/hid/drivers/hid-hori-control-systems/*0F0D:017A*/invert_axes`, for Clutch type:  `echo "clutch 1" > /sys/bus/hid/drivers/hid-hori-control-systems/*0F0D:017A*/invert_axes` and for Brake type:  `echo "brake 1" > /sys/bus/hid/drivers/hid-hori-control-systems/*0F0D:017A*/invert_axes`.  

Install the udev rules (`sudo make udev-rules`) to change them without root, e.g. from Oversteer.

#### Automatic Axis Swap for Steam (Wine/Proton)

To toggle `swap` automatically when launching a game through Steam, install the helper script:

```shell
sudo make install-scripts
```

Then set your game's Steam Launch Options to:

```
hori-switch %command%
```

This sets `swap` to `on` while the game runs and restores `off` when it exits (requires the udev rules above)

#### Additional Features

* Button 5 can be used as a left mouse button. In Wine/Proton you have now a Virtual Mouse.
* Wheel and Shifter have full mapping Support like the latest Windows driver an Hori Device Manager
<img width="1467" height="953" alt="hori_control_system_manager-keymapping" src="https://github.com/LinuxGamesTV/hori_control_systems_manager/blob/master/data/hori_control_system_manager-keymapping-readme.png" />
<img width="1467" height="953" alt="Lenkrad_Tastenmapping" src="https://github.com/user-attachments/assets/f6a57f3c-fb2b-4c12-baf3-c2d75bdb6b19" />
<img width="1379" height="845" alt="Shifer_Tasten_Mapping" src="https://github.com/user-attachments/assets/3c4f794f-5925-4828-a313-ec5061dc8697" />
  
* The steering wheel behaves the same as under Windows. The left analog stick can now be used as a mouse in native and via Wine/Proton.
* The shifter is fully working now, too.

This kernel driver is in Beta now.

## compatible Games

| Game | Version | Axis Mode | FFB | Buttons | ControlLer | Special features |
|---|---|---|---|---|---|---|
| Scania Truck Driving Simulator | Wine/Proton | on | Yes | full | Wheel and Shifter | Inverted axes |
| American Truck Simulator | Native | off | Yes | full | Wheel and Shifter |  |
| American Truck Simulator | Wine/Proton | on | Yes | full | Wheel and Shifter |  |
| Euro Truck Simulator 2 | Native | off | Yes | full | Wheel and Shifter |  |
| Euro Truck Simulator 2 | Wine/Proton | on | Yes | full | Wheel and Shifter   ||
| The Bus | Wine/Proton | off | Yes | full | Wheel and Shifter |  |
| Bus Simulator 16 | Wine/Proton |  |  |  |  |  |
| Bus Simulator 18 | Wine/Proton |  |  |  |  |  |
| Bus Simulator 21 Next Stop | Wine/Proton | auto | Yes | 32 | Wheel only |  |
| Bus Simulator 27 | Wine/Proton |  |  |  |   |  |
| Bus Bound | Wine/Proton |  |  |  |  |
| Bus Driver | Wine/Proton |  |  |  |  |
| Trucks & Trailers | Wine/Proton | on | ? | No | Wheel or Shifter only | Inverted axes |


## Known Bugs:

* Mouse Button (BTN_TOP_2) don't works correctly in the native Linux ETS2/ATS Version on the in-game Maps (fast travel/world map).
* You can't use the Euro Truck Simulator 2/American Truck Simulator auto configuration, because the autoconfig don't find the wheel and shifter.
  
## Testing
```shell
# Create a debug build
make debug

# Load built module. It will automatically reload
# it if it was loaded previously
sudo make load
```

## DKMS install
DKMS will install the module into system, and will update it every time you update your kernel. The module will persist after reboots.
It's the preferrable way to install it on most distros.

1. Install `dkms` package from your distro package manager
2. Clone repository to `/usr/src/hid-hori`
3. Install the module:
```
sudo dkms install /usr/src/hid-hori
```
4. Reboot

**I cannot be held responsible for any damage to the device. The use of this driver is at your own risk**

![Pedals_work](https://github.com/user-attachments/assets/7f347458-5c01-4d28-bd4c-e2b78a502ef2)

[Installation](https://github.com/LinuxGamesTV/hori_control_systems/wiki)

[Configuration](https://github.com/LinuxGamesTV/hori_control_systems/wiki/Configuration)
