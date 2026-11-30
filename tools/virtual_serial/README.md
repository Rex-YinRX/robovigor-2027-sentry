# `tools/virtual_serial/` —— 无 STM32 时的虚拟串口联调工具

未连接实体电控板时，可用 `socat` 创建一对本地虚拟串口验证 `rv_serial` 收发：

```bash
# 终端 1：建立虚拟串口对 (/tmp/rv_vtty_ros <-> /tmp/rv_vtty_mcu)
bash tools/virtual_serial/run_socat_pair.sh

# 终端 2：启动虚拟下位机收发示例
python3 tools/virtual_serial/virtual_mcu_emulator.py --port /tmp/rv_vtty_mcu --role gimbal

# 终端 3：启动上位机串口桥节点
ros2 launch rv_serial gimbal_bridge.launch.py serial_port:=/tmp/rv_vtty_ros
```
