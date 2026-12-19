# 标定、测点与模型存档

旧车的全部标定快照、测点记录及 V1–V5 模型存档已随新车参数更新一并删除，APK 构建时在 `shot_model.json` 不存在的情况下不再打包旧射击模型。

## 新车数据使用流程

1. 先在车端按 `01 → 04 → 06 → 07` 完成新车标定；`06` 会在 Hub `/sdcard/FIRST/biobuzz/` 下自动生成新的 `shot_records.json`。
2. 在 [射击拟合工作台](../射击拟合工作台/index.html) 导入新车 `shot_records.json`，拟合导出新的 `shot_model.json`。
3. 可将新车 `shot_model.json` 回传至 Hub `/sdcard/FIRST/biobuzz/shot_model.json`，或放回本目录后重新构建 APK 自动打包到 `assets/biobuzz/shot_model.json`。
4. 车端加载优先级：Hub 本机 `/sdcard/FIRST/biobuzz/shot_model.json` → APK 内置 `shot_model.json` → `06` 测点实时拟合 → 几何自瞄保底。

具体操作见 [项目 README](../README.md) 和 [工作台说明](../射击拟合工作台/README.md)。
