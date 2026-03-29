# whi_battery_monitor
Acquiring battery info like SOC (State Of Charge) and publish message "whi_interfaces::WhiBattery" with custom configured topic. From version 00.12, auto charging mechanism was integrated

## Dependency
```
sudo apt install ros-foxy-control-msgs
```

```
git clone https://github.com/xinjuezou-whi/whi_interfaces.git
git clone https://github.com/xinjuezou-whi/whi_move_base.git
```

## Auto charging logic sequence
whi_battery_monitor poolings the SOC, then initiates the charging action if the charge-needed threshold is reached. It interacts with both whi_move_base and whi_pose_registration nodes through the action mechanism, and handles charging with charger through the message mechanism: 

![charging_logic drawio](https://user-images.githubusercontent.com/72239958/236809950-7b5df339-c17e-4b9d-bdc8-28784ced8c7b.png)

## State transfer
![charging_logic-Page-4 drawio](https://github.com/xinjuezou-whi/whi_battery_monitor/assets/72239958/93868feb-b305-4189-8e1e-1bc334a4434c)

## Debugging the process logic
Define the macro "DEBUG_INTERACTION" in file "whi_battery_monitor.h" and re-compile
```
#define DEBUG_INTERACTION 1
```

In mode of DEBUG_INTERACTION, whi_battery_monitor subscribes topic "debug_auto_charge" with type "whi_interface/WhiEng". User can publish such message to simulate the SOC of battery. Then open another terminal to publish the simulated battery SOC:
```
ros2 topic pub -1 /debug_auto_charge whi_interfaces/msg/WhiEng "{eng_flag: <SOC>}"

# e.g. if the namespace of robot is "whi_01", we want it to be charged while the charging threshold is set as 20%
# ros2 topic pub -1 /debug_auto_charge whi_interfaces/msg/WhiEng "{eng_flag: 19}"
```
