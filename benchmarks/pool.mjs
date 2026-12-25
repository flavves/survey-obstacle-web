import os from 'node:os';
import { fileURLToPath } from 'node:url';
import { isMainThread, parentPort, Worker, workerData } from 'node:worker_threads';

export const DEFAULT_WORKERS = Math.max(1, Math.min(12, Math.floor(os.availableParallelism() * 0.6)));

// Answers tasks when `url` was started by runPool. Importing the module elsewhere has no effect.
export function serveTasks(url, handler) {
  if (isMainThread || workerData !== url) return;
  parentPort.on('message', ({ id, task }) => parentPort.postMessage({ id, result: handler(task) }));
}

// Runs every task in worker threads that load the module at `url`. Results keep the order of the tasks.
export function runPool(url, tasks, workers) {
  return new Promise((resolve, reject) => {
    const results = new Array(tasks.length);
    let next = 0;
    let done = 0;
    if (!tasks.length) resolve([]);
    for (let w = 0; w < Math.min(workers, tasks.length); ++w) {
      const worker = new Worker(fileURLToPath(url), { workerData: url });
      const feed = () => {
        if (next < tasks.length) worker.postMessage({ id: next, task: tasks[next++] });
        else worker.terminate();
      };
      worker.on('message', ({ id, result }) => {
        results[id] = result;
        if (++done === tasks.length) resolve(results);
        feed();
      });
      worker.on('error', reject);
      feed();
    }
  });
}
