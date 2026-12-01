# stimulus/（用户维护）

本目录归用户维护：`nav_single.py` 由用户自己实现，不在测试平台里代写。

## 约定

- `run.sh` 只做旁路观察，**不会**调用本目录的任何脚本；你需要另开终端运行
  `nav_single.py`，并在观察窗口（默认 120 秒，`S3_TIMEOUT` 可调）内发出目标。
- 可选接口：如果希望 `plan_path` 判“到点偏差”，在这里放一个 `goal.json`：

  ```json
  {"x": 2.0, "y": 1.0}
  ```

  没有这个文件时，`plan_path` 只判路径非空与起点贴位姿，末端坐标只记录不判定。
- 也可以不改文件，运行时给探针传 `--goal x,y`；但 `run.sh` 目前不透传参数，
  单跑 `python3 observe/plan_path.py --goal 2.0,1.0` 有效。
