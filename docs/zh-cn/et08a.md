# ET08A 遥控器接入

ET08A 通过 RF206S 的 W.BUS 输出作为 `RemoteControl` 的输入源。


| 通道 | 拨杆 | S.BUS 原始值 | 组件输出 |
| --- | --- | --- | --- |
| CH5 | SB | `353 / 1024 / 1694` | `/remote/switch/right`，`UP / MIDDLE / DOWN` |
| CH6 | SC | `353 / 1024 / 1694` | `/remote/switch/left`，`UP / MIDDLE / DOWN` |
| CH7 | SA | `353 / 1694` | `/remote/switch/sa`，`UP / DOWN` |
| CH8 | SD | `353 / 1694` | `/remote/switch/sd`，`UP / DOWN` |

SA、SD 的中间区间输出 `UNKNOWN`。丢帧或失控标志触发时，以及有效输入超时达到 100 ms 时，ET08A 的拨杆状态清为 `UNKNOWN`，摇杆清零。

### 硬件组件接入

在现有硬件组件中持有一个 [`device::Et08a`](../../../rmcs_ws/src/rmcs_core/src/hardware/device/et08a.hpp) 实例。构造组件时将它注册到现有的 [`device::RemoteControl`](../../../rmcs_ws/src/rmcs_core/src/hardware/device/remote_control.hpp)，并保证驱动实例在使用期间存活。

```cpp
// 构造时注册遥控输入源。
remote_control_.register_et08a(&et08a_);

// 仅在 ET08A 所连接的 UART 接收回调中传入 SDK 数据。
et08a_.store_status(data.uart_data, data.idle_delimited);

// 硬件组件的周期性 update() 中更新遥控器接口。
remote_control_.update();
```

使用其他板口时，先确认该口能向 SDK 提供正确的 S.BUS 字节和帧末空闲标记，再沿用同样的接入方式。当前实机验收使用 LiteBoard DBUS。

默认通道映射为 `[2, -1, 3, -4, 5, 6, 7, 8]`，依次对应右摇杆 X/Y、左摇杆 X/Y、SB、SC、SA、SD。自定义映射可在构造 `Et08a` 时传入，负号表示反向。旧七项映射的第七项用于 SA，SD 使用剩余的一路。

### 控制组件读取

`/remote/*` 是 `rmcs_executor` 的组件数据接口，在同一个执行器中用 `register_input` 绑定。原有控制组件可继续使用 `/remote/switch/right` 和 `/remote/switch/left`。当前输入源切换到其他遥控器时，SA、SD 输出 `UNKNOWN`。需要读取这两路的组件可按以下方式绑定。

```cpp
// 组件成员，类型定义见 <rmcs_msgs/switch.hpp>。
using Switch = rmcs_msgs::Switch;
InputInterface<Switch> switch_sa_;
InputInterface<Switch> switch_sd_;

// 构造函数中注册为可选输入。
register_input("/remote/switch/sa", switch_sa_, /*required=*/false);
register_input("/remote/switch/sd", switch_sd_, /*required=*/false);

// update() 中读取，按业务需求处理 UP、DOWN 和 UNKNOWN。
const auto sa = switch_sa_.ready() ? *switch_sa_ : Switch::UNKNOWN;
const auto sd = switch_sd_.ready() ? *switch_sd_ : Switch::UNKNOWN;
```