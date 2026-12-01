# whi_modbus_server
ModBUS server under ROS 2

## Dependency
```
git clone https://github.com/xinjuezou-whi/whi_interfaces.git
```

## Advertised topic
**modbus_request**

```
# client takes the charge of CRC
ros2 topic pub -1 /modbus_request whi_interfaces/msg/WhiModBus "{instance: {device: 2, func: 6, data: [0, 0, 0, 3, 201, 248], crc_size: 2}}"

# leave the CRC to server
ros2 topic pub -1 /modbus_request whi_interfaces/msg/WhiModBus "{instance: {device: 2, func: 6, data: [0, 0, 0, 3], crc_size: 0}}"
```

## Advertised service
**modbus_request**

```
# client takes the charge of CRC
ros2 service call /modbus_request whi_interfaces/srv/WhiSrvModBus "{instance: {device: 2, func: 6, data: [0, 0, 0, 3, 201, 248], crc_size: 2}}"

# leave the CRC to server
ros2 service call /modbus_request whi_interfaces/srv/WhiSrvModBus "{instance: {device: 2, func: 6, data: [0, 0, 0, 3], crc_size: 0}}"
```

## Configuration

```
whi_modbus_server:
  ros__parameters:
    serials: { '/dev/ttyUART_485_1': 115200, '/dev/ttyUART_485_2': 115200 }
    with_bond: true
    heart_beat_period: 0.1
    heart_beat_timeout: 4.0
    debug:
      print_debug_rw: false
      print_debug_restored: false
```
