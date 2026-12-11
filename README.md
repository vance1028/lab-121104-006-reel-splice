# 放线滚轮与交班卡扣

使用 Icarus Verilog 11.0 和 Yosys 0.23。接线、电气时序和输入格式见 `interface.md`；仲裁器契约与逐条对照见 `docs/contract.md`。仿真结果在终端，波形保存在 `build/`。

`sh bench.sh simulate routine` 读取普通数据。`sh bench.sh simulate boundary` 读取边界数据。`sh bench.sh synthesize-source` 检查传感器夹具的数字部件。

仲裁器与现场台架：

- `rtl/spool_arbiter.v`：可综合的放线段仲裁器（双读头共标、有向余长区间、打印回执）。
- `bench/arbiter_tb.v`：以冻结夹具 `bench_source` 为真实机械的现场台架，覆盖换盘、复制脉冲、读头局部复位、跨代、回转与重打。
- `sh bench.sh simulate-arbiter` 运行台架，`sh bench.sh synthesize-arbiter` 检查无锁存器综合，`sh bench.sh verify` 串起两者。
