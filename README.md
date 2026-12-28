# Humanoid SDK

人形 Python SDK：本体 31 槽控制／状态、统一末端与手指交互，以及按需加载的本地 ONNX 示例。Python 导入名为 `locomotion_aorta`。

- [对外文档首页](https://vitadynamics.feishu.cn/wiki/Mu1hw8wcSiKw3ykDGtAcvgXpnAg)
- [SDK 手册稳定入口](https://vitadynamics.feishu.cn/wiki/OG6KwVrf8i0fNdk2oGTc3nDKnFh)
- [Releases 与实际交付包](https://github.com/VitaDynamics/humanoid-sdk/releases)

当前接口手册及历史归档已发布到上方 SDK 手册稳定入口，包含本体控制与末端交互图示。客户不需要机器人主仓库、Bazel 或私有 schema 源码。

## 当前版本

本次候选版本为 **2.0.0 RC1**：Python 包版本 `2.0.0rc1`，计划发行标签 `v2.0.0-rc.1`，不等同于 2.0.0 正式版。实际发布状态和下载文件以上方 Releases 页面为准。安装必须有匹配机器人版本的同版本 SDK wheel 和完整 bundle，不能把依赖预发布或源码版本当作已交付安装包。

自 1.0.1 RC3 起包含 SDK #27 的显式 BodyCmd4 电机 A/B 命令及对应 MCAP 解析。
默认 BodyCmd3 继续表示踝 PR；使用 v4 时须匹配固件的 `motor_theta` 配置。
已发布的 1.0.1 RC2 安装包保持原有默认 v3 行为。

2.0.0 RC1 配套预发布人形消息包 `vbot-humanoid-msgs==0.2.0+pr156`与正式 Aorta `2026.11.23`（ABI 15），
包含显示消息绑定、屏幕控制、原始音频录制以及 A 样前视 960×768 原始 NV12 订阅（Aorta SHM 与 S100 本机 `hb_mem` 零拷贝 IPC）例程。既有 1.0.1 RC3 安装仍以原交付清单为准。
候选版使用 `/body_state`（BodyState v4）、`/body_cmd`（BodyCmd v6）、
`/get_robot_info`（RobotInfo v3）与 `/control/*`（Control v5）。
BodyInfo 分别声明物理电机与虚拟关节顺序，EXTERNAL 入口通过
`joint_space=JointSpace.VIRTUAL` 或 `JointSpace.MOTOR` 选择已支持的空间。
A 样可同时具有 30 个物理电机和 31 个虚拟关节。BodyCmd 客户端时间戳为 Unix 微秒。
末端执行器迁移到 `/end_effector/*`，既有 payload 版本继续适用。

屏幕例程还需要 Pillow。2.0.0 RC1 完整 bundle 计划附带双架构 Pillow wheel，
可用 `python -m pip install --no-index --find-links ./wheelhouse Pillow==12.0.0` 安装。

| 项目 | 支持范围 |
| --- | --- |
| Python / 主机 | CPython 3.10.x；Linux x86_64 或 aarch64；发布基线 manylinux_2_35 |
| Body | 默认 BodyCmd3（踝 PR）；显式 BodyCmd4（踝电机 AB）；BodyState3 / BodyInfo 始终为 PR；31 槽 |
| Control | 请求、ACK、状态协议 4 |
| EndEffector | Info1 / Cmd2 / State2 / Touch1；SetTouch2；支持 `ControlMode.CURRENT`（纯 SI 安培 `A`，无 0..1000 归一化；BrainCo Revo2 支持能力位授权的 6 轴电流，电流模式须 500 ms 内周期保活，超时自动撤防） |
| 依赖 | 固定组合见 `compatibility.json`；不跨代混装 |
| native | SDK wheel 内置编解码和按需加载的 ONNX 组件，无纯 Python 降级包 |

## 安装与只读检查

以下仅从已交付、确含 `2.0.0rc1` SDK wheel 的完整 bundle 根目录运行。SDK 默认在用户 PC；只有明确在 S100 本机运行时，先 source `/app/script/env.sh`，再激活 venv。使用新环境，保留旧安装。

```bash
python3.10 -m venv venv
source venv/bin/activate
python -m pip install --no-index --find-links ./wheelhouse 'locomotion-aorta[trace]==2.0.0rc1'
python -m pip check
python examples/body_state_subscriber/body_state_subscriber.py --help
```

随后按配套网络手册在仓库外准备私有 `config/pc_session_peer.json5` 副本，填写部署方给出的网络、namespace 和认证。不要直接使用仍含占位符的模板。Node 创建前设置真实绝对路径及实际 group：

```bash
export ZENOH_SESSION_CONFIG_URI="$HOME/.config/vita/pc_session_peer.json5"
export AORTA_GROUP=default  # 仅在部署方确认此组时使用
python examples/body_state_subscriber/body_state_subscriber.py --group "$AORTA_GROUP" --timeout 5
```

当前 Aorta Core 的有效 group 由 `AORTA_GROUP`／默认值决定；仅设置 `--group` 或 `SDK_GROUP` 不够。不能只改 session mode、删除认证或复制机器人回环地址给 PC。

## 示例

| 需求 | 入口 |
| --- | --- |
| 本体只读 | `examples/body_state_subscriber/body_state_subscriber.py` |
| 原始语音订阅并保存 WAV | `examples/raw_audio/raw_audio_subscriber.py`，说明见同目录 README |
| 原始 NV12 图像订阅（Aorta SHM） | `examples/camera/raw_nv12_subscriber.py`，说明见同目录 README |
| 原始 NV12 零拷贝订阅（S100 `hb_mem` IPC） | `examples/camera/hbmem_nv12_subscriber.py`，说明见同目录 README |
| 末端只读 | `examples/end_effector_state_subscriber/end_effector_state_subscriber.py` |
| 本体控制 | `examples/external_control/external_control.py` |
| 手指／夹爪／OP3 | `examples/end_effector/`，各设备入口及 `--help` |
| 本地模型 | `examples/teleop_policy/`、`examples/velocity_mode/`、`examples/wbc_tracking_mode/` |
| 只读 MCAP | `examples/brainco_hand/` |
| 屏幕显示（独立预发布例程，需配套显示依赖） | `examples/display/display_custom.py`，说明见同目录 README |

`--help`、安装或只读通过不授予运动许可。动作须单独授权并确认可靠支撑、活动／夹持区域无人、有人看护和急停可用。进入 ACK 不等于实际 RUNNING；正常退出走 CANCEL→PASSIVE，可能使负载肢体下落。客户端异常退出不保证释放所有权，不自动重试动作。

## 开发与维护

参考手册在独立文档仓维护，本仓只保留真实入口和开发说明。历史说明已标记 ARCHIVE，保存在 `docs/archive/`，不作为当前合同。SDK 校验结构、有限数值、身份和能力。末端 BrainCo Revo2、Linker L6、AGX、OP3 的有限超界值原样交给配套服务端限幅。本体范围继续由服务器 EXTERNAL 执行，普通 q/tau/kp/kd 裁剪、dq 越界拒绝。

本 RC 的 Trace 可在 `PullController`、`ExternalController` 或只读
`PullStateSource` 构造时指定 `trace_output="trial.ftrace"`。本体与连接上的
末端继续使用原来的发布／读取 API，SDK 自动采集；不要求包装 demo。
默认关闭，完整性可读 `controller.trace_health`。格式和当前验证边界见
[Trace 说明](trace/README.md)。上面的 `[trace]` 安装包含离线摘要／网页所需的依赖；
只需核心 SDK 时可省略该 extra。既有 `1.0.0rc1` 安装包不含此功能。

本地检查入口为 `make check`；native 安装测试、生成绑定测试和设备验收分别记录。ONNX 构建与审计见 `demo_onnx/README.md`。`AGENTS.md` 为 agent 规则唯一正文，`CLAUDE.md` 保持相对软链接。不要在安装步骤启动运动示例。

原生踝策略可显式构造 `BodyCmd(..., protocol_version=BODY_CMD_MOTOR_THETA_PROTOCOL_VERSION)`。
v4 的踝槽 4/5/10/11 中 q、dq、tau、kp、kd 均属于电机 A/B 坐标，SDK 不做 PR/AB 转换。
须配套支持该合同的固件和 `ankle_command_space: motor_theta`、`ankle_virtual_pd_intent: false`；
普通 PR 示例继续使用默认 v3。状态和发现中的 PR 限位不能当作 AB 命令限位。
