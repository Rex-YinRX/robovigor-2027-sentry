# `rv_serial` —— 上下位机 `0xA5` 双向串口通信包

- **运行位置**：Nano-A 运行 `gimbal_bridge_node`（接云台 STM32 `/dev/rv_gimbal`）；Nano-B 运行 `chassis_bridge_node`（接底盘 STM32 `/dev/rv_chassis`）。
- **协议规范**：详见 [`docs/serial_protocol.md`](../../docs/serial_protocol.md)（**修改 `protocol.py` 字段前必须先与队长和电控组对齐！**）。

## 已修复的老代码问题
1. **补齐缺失的接收状态机**：老代码 `comm_node` 只能单向发自瞄角度，无法接收云台 IMU、弹速和裁判系统数据；现已在 `protocol.py` 补齐带 CRC8/CRC16 校验与抗粘包重同步的 `FrameUnpacker`。
2. **根除双重取反与双重死区**：老代码在自瞄里取了一次负号、做了 `0.35°` 死区，在串口节点里又取了一次负号和死区。现串口层严格透传右手系弧度值，绝不篡改符号。

## 现有问题与队员对接思考方向
1. **断电复活后的大 Yaw 零位同步**：2027 规则下哨兵战亡或吃黄牌时底盘/云台会断电而 Orin Nano 不断电。重上电瞬间下位机发来的 `big_yaw_encoder_rad` 是否存在归零跳变？需要与电控确认绝对值编码器零位及重上电握手策略。
2. **底盘轮速里程计积分漂移**：当前 `chassis_bridge_node.py` 内的轮速航位推算仅作简单二维积分，全向轮横移打滑时误差较大，实车导航定位应以 Mid-360S 激光里程计为准，思考轮速与 IMU 如何在异常时做兜底校验。
