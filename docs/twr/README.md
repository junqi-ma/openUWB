# TWR（Two-Way Ranging）模块状态说明

TWR 原型代码与历史评审/阶段文档暂未纳入主线维护，已完整归档至独立分支与标签：
- 分支：`archive/twr-prototype`
- 标签：`archive/twr-prototype-2026-12`

`main` 分支架构上保留 `support → dsp → phy_hrp → twr` 层位。后续若重启测距功能（例如基于 FiRa / IEEE 802.15.4z 重新设计），将在此层位重新实现；如需查阅旧版 SS/DS-TWR 原型与 ToF 数学推导，请切换或检出 `archive/twr-prototype`。
