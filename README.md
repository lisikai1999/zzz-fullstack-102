# 6-DOF 串联机器人运动学仿真与轨迹规划系统

## 功能特性

### 后端 (FastAPI + SQLite + NumPy)
- **DH 参数建模**: 标准 DH 参数定义 6 轴机器人
- **正运动学**: 由关节角计算末端执行器 4×4 位姿矩阵
- **逆运动学**: 阻尼最小二乘数值求解，多初值搜索所有可行解，选择行程最短解
- **轨迹规划**:
  - 关节空间: 五次多项式插值，起止速度和加速度连续
  - 笛卡尔空间直线: 末端直线运动，中间点反解关节角
  - 笛卡尔空间圆弧: 三点定圆弧路径
  - 奇异位形检测与绕行
- **碰撞检测**: 连杆胶囊体近似，与环境球/盒障碍物距离计算，安全余量内标红
- **数据持久化**: SQLite 存储轨迹、位姿、障碍物配置

### 前端 (Vue 3 + Three.js + Element Plus)
- **3D 可视化**: 关节可旋转的 6 轴机器人模型
- **轨迹回放**: 实时动画播放规划轨迹
- **碰撞标记**: 轨迹上碰撞点标红显示
- **曲线图表**: 关节角度/速度/加速度、末端位置、碰撞距离曲线
- **交互控制**: 滑块调节关节角、实时正运动学更新

## 快速启动

### 后端
```bash
cd backend
pip install -r ../requirements.txt
uvicorn backend.main:app --reload --host 0.0.0.0 --port 8000
```

注意：需从项目根目录运行，或设置 PYTHONPATH：
```bash
cd /path/to/project
PYTHONPATH=. uvicorn backend.main:app --reload --port 8000
```

### 前端
```bash
cd frontend
npm install
npm run dev
```

前端开发服务器默认在 `http://localhost:5173`，API 请求自动代理到后端 8000 端口。

## API 端点

| 方法 | 路径 | 说明 |
|------|------|------|
| GET | `/api/robot/info` | 获取机器人 DH 参数和关节限位 |
| POST | `/api/kinematics/forward` | 正运动学 |
| POST | `/api/kinematics/inverse` | 逆运动学 (所有解 + 最优选择) |
| POST | `/api/kinematics/jacobian` | 雅可比矩阵计算 |
| POST | `/api/trajectory/joint-space` | 关节空间五次多项式轨迹 |
| POST | `/api/trajectory/cartesian-linear` | 笛卡尔直线轨迹 |
| POST | `/api/trajectory/cartesian-arc` | 笛卡尔圆弧轨迹 |
| POST | `/api/trajectory/multi-segment` | 多段连续轨迹 |
| POST | `/api/collision/check` | 单配置碰撞检测 |
| GET | `/api/obstacles` | 获取默认障碍物 |
| GET/POST | `/api/poses` | 保存/获取位姿 |
| GET | `/api/trajectory/list` | 轨迹列表 |

## 技术架构

```
├── backend/
│   ├── main.py          # FastAPI 应用入口
│   ├── kinematics.py    # DH 建模、正/逆运动学
│   ├── trajectory.py    # 轨迹规划 (五次多项式、笛卡尔路径)
│   ├── collision.py     # 碰撞检测 (胶囊体-障碍物距离)
│   └── database.py      # SQLite 数据持久化
├── frontend/
│   ├── src/
│   │   ├── App.vue
│   │   ├── components/
│   │   │   ├── RobotViewer.vue      # Three.js 3D 可视化
│   │   │   ├── ControlPanel.vue     # 关节控制 & 轨迹规划面板
│   │   │   └── TrajectoryCharts.vue # Canvas 曲线图表
│   │   └── api/robot.js             # API 请求封装
│   └── package.json
└── requirements.txt
```
