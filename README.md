# whi_battery_monitor
Acquiring battery info like SOC (State Of Charge) and publish message "whi_interfaces::WhiBattery" with custom configured topic. From version 00.12, auto charging mechanism was integrated

## Dependency
```
git clone https://github.com/xinjuezou-whi/whi_interfaces.git
```

## Auto charging logic sequence
whi_battery_monitor poolings the SOC, then initiates the charging action if the charge-needed threshold is reached. It interacts with both whi_move_base and whi_pose_registration nodes through the action mechanism, and handles charging with charger through the message mechanism: 

![charging_logic drawio](https://user-images.githubusercontent.com/72239958/236809950-7b5df339-c17e-4b9d-bdc8-28784ced8c7b.png)
