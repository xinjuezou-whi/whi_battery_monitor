# whi_battery_monitor
Acquires battery info like SOC (State Of Charge) and publishes a message "whi_interfaces::WhiBattery" with a custom-configured topic. From version 00.12, the auto-charging mechanism was integrated

## Dependency
```
sudo apt install ros-$ROS_DISTRO-control-msgs
```

```
git clone https://github.com/xinjuezou-whi/whi_interfaces.git
```

## Auto charging logic sequence
whi_battery_monitor polls the SOC, then initiates the charging action if the charge-needed threshold is reached.
<img width="1000" height="621" alt="auto_charge_state_machine drawio" src="https://github.com/user-attachments/assets/5435e4bf-af45-41e1-9355-78ba50f89e1f" />


## Advertised message

**whi_state**(whi_interfaces::msg::WhiState)

## Advertised services

**battery_state**(whi_interfaces::srv::WhiSrvBatteryState)

Example of a service request:
```
ros2 service call /battery_state whi_interfaces/srv/WhiSrvBatteryState "{}"
```

**forced_docking**(std_srvs::srv::Trigger)

Example of a service request:
```
ros2 service call /forced_docking std_srvs/srv/Trigger "{}"
```

**forced_undocking**(std_srvs::srv::Trigger)

Example of a service request:
```
ros2 service call /forced_undocking std_srvs/srv/Trigger "{}"
```

## Debugging the process logic
Configure the param `debug/simulate_charge` to true to simulate the SOC by publishing the message `whi_interface/msg/WhiEng`
```
debug:
  simulate_charge: true
  print_state: false
```

Then open another terminal to publish the simulated battery SOC:
```
ros2 topic pub -1 /debug_auto_charge whi_interfaces/msg/WhiEng "{eng_flag: <SOC>}"

# e.g. if the namespace of the robot is "whi_01", we want it to be charged while the charging threshold is set to 20%
# ros2 topic pub -1 /whi_01/debug_auto_charge whi_interfaces/msg/WhiEng "{eng_flag: 19}"
```
