# Maps 目录说明

本目录按场景分开存放 SLAM 建图产生的地图文件。

## 目录结构

```
maps/
├── lab/                    # 实验室场景地图
│   ├── lab_map_3d.pgm      # 3D SLAM 投影 2D 栅格图像
│   ├── lab_map_3d.yaml     # 对应配置（分辨率、原点）
│   ├── lab_map.pgm         # 2D SLAM 栅格图像
│   ├── lab_map.yaml        # 对应配置
│   └── rtabmap.db          # rtabmap 完整 3D 数据库
├── warehouse/              # 仓库场景地图
│   ├── warehouse_map_3d.pgm
│   ├── warehouse_map_3d.yaml
│   └── rtabmap.db
└── README.md
```

## 保存地图

```bash
./slam/save_map_3d.sh --scene lab        # 保存实验室地图
./slam/save_map_3d.sh --scene warehouse  # 保存仓库地图
```

## 查看地图

```bash
./slam/view_map.sh maps/lab/lab_map_3d.yaml
./slam/view_map.sh maps/warehouse/warehouse_map_3d.yaml
```

## 路径规划

```bash
# 实验室
./slam/run_nav_saved.sh --scene lab --view

# 仓库
./slam/run_nav_saved.sh --scene warehouse --view
```

## 坐标系说明

| 场景 | 狗起点(世界系) | map 原点 |
|------|---------------|----------|
| lab | (-8.5, 0) | 狗起点 |
| warehouse | (-9, -9) | 狗起点 |

世界系 → map 系：`(x - origin_x, y - origin_y)`
