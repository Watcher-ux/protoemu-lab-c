"""RTL-vs-model differential tests for the lab-c cluster (icarus + cocotb).
Run from anywhere: python3 test/engine/run.py   (TRIALS=n SEED=s to vary)."""
import os
import sys
from cocotb_tools.runner import get_runner

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "..", "src")
build = os.path.join(HERE, "sim_build")
runner = get_runner("icarus")
runner.build(timescale=("1ns", "1ps"),
             sources=[os.path.join(SRC, "protoemu_engine.v"), os.path.join(SRC, "protoemu_cluster.v"),
                      os.path.join(HERE, "tb_cluster.v")],
             hdl_toplevel="tb_cluster", build_dir=build, always=True)
res = runner.test(hdl_toplevel="tb_cluster", test_module="test_rtl_vs_model", test_dir=HERE,
                  build_dir=build, results_xml=os.path.join(build, "results.xml"))
from cocotb_tools.check_results import get_results  # noqa: E402
total, fails = get_results(res)
print(f"engine diff tests: {total - fails}/{total} passed")
sys.exit(1 if fails else 0)
