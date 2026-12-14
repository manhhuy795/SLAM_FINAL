// Task statuses after which a task never runs again (shared by dashboard, map, tasks and robot views).
export const TERMINAL_TASK_STATUSES = new Set([
  'COMPLETED',
  'FAILED',
  'CANCELLED',
]);
