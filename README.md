# Python Flight Sim Web Game

这是一个将原始 Python 飞行模拟项目改造成 **网页游戏** 的版本。

## 技术栈

- 后端：Python 标准库 `http.server`（提供静态资源与本地开发服务）
- 前端：HTML5 Canvas + JavaScript

## 运行方式

### 1) 安装依赖

```bash
pip install -r requirements.txt
```

### 2) 启动本地服务器

```bash
python app.py
```

默认地址：`http://127.0.0.1:8000`

## 游戏控制

| 按键 | 功能 |
|---|---|
| W / S | 俯仰（机头下 / 机头上） |
| A / D | 滚转（左 / 右） |
| Q / E | 偏航（左 / 右） |
| Shift / Ctrl | 增加 / 减少油门 |
| R | 重置飞行状态 |

## 当前实现内容

- 地平线姿态仪（受 Pitch/Roll 影响）
- HUD 实时数据显示（速度、高度、油门、姿态）
- 基础飞行动力学近似（油门影响速度、俯仰影响爬升）
- 高度带（Altitude Tape）可视化

## 目录结构

```text
.
├── app.py
├── web/
│   ├── index.html
│   ├── styles.css
│   └── game.js
├── requirements.txt
└── README.md
```
