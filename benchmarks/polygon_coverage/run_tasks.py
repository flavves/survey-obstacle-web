"""Runs plan_one for every task on stdin and writes one JSON result per line."""
import json
import os
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

PLANNER = "/ws/devel/lib/okmen_bench/plan_one"
TIME_LIMIT = int(os.environ.get("TIME_LIMIT", "120"))  # seconds per task


def run(task):
    head = {"id": task["id"], "method": task["method"]}
    with tempfile.TemporaryDirectory() as folder:
        source, target = os.path.join(folder, "task.json"), os.path.join(folder, "result.json")
        with open(source, "w") as file:
            json.dump(task, file)
        try:
            done = subprocess.run([PLANNER, source, target], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                                  timeout=TIME_LIMIT)
        except subprocess.TimeoutExpired:
            return {**head, "error": f"no answer within {TIME_LIMIT} s"}
        if not os.path.exists(target):
            lines = done.stderr.decode(errors="replace").strip().splitlines()
            return {**head, "error": f"crashed with code {done.returncode}: {lines[-1][:200] if lines else ''}"}
        with open(target) as file:
            return {**head, **json.load(file)}


tasks = json.load(sys.stdin)
with ThreadPoolExecutor(int(os.environ.get("WORKERS", "1"))) as pool:
    for result in pool.map(run, tasks):
        print(json.dumps(result), flush=True)
