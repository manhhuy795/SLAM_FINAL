import { useCallback, useEffect, useState } from 'react';

import {
  getRobots,
  getTasks,
  pauseTask,
  resumeTask,
  cancelTask,
  createTaskProof,
  startTask,
  verifyTaskPickup,
  verifyTaskUnload,
} from '../../services/api';
import {
  subscribeRealtime,
  subscribeRealtimeStatus,
} from '../../services/realtime';
import { TERMINAL_TASK_STATUSES } from '../../shared/taskStatus';




const TASK_STAGE_MAP = {
  WAITING: {
    label: 'Đang chờ',
    step: 1,
    tone: 'amber',
  },

  MOVING_TO_PICKUP: {
    label: 'Đang đến điểm nhận',
    step: 2,
    tone: 'amber',
  },

  ARRIVED_AT_PICKUP: {
    label: 'Đã đến điểm nhận',
    step: 3,
    tone: 'amber',
  },

  PICKUP_CONFIRMED: {
    label: 'Đã xác nhận nhận hàng',
    step: 4,
    tone: 'green',
  },

  TRANSPORTING: {
    label: 'Đang vận chuyển',
    step: 5,
    tone: 'green',
  },

  ARRIVED_AT_DELIVERY: {
    label: 'Đã đến điểm giao',
    step: 6,
    tone: 'green',
  },

  DELIVERY_CONFIRMED: {
    label: 'Đã xác nhận giao hàng',
    step: 7,
    tone: 'green',
  },

  COMPLETED: {
    label: 'Hoàn thành',
    step: 8,
    tone: 'green',
  },
};


export default function ActiveTasks({
  operatorId,
  amrLiveOnline = false,
  onOpenCamera = null,
}) {
  const [tasks, setTasks] = useState([]);
  const [robots, setRobots] = useState([]);
  const [loading, setLoading] = useState(true);
  const [error, setError] = useState(null);

  const [actionTaskId, setActionTaskId] = useState(null);


  const loadTasks = useCallback(async () => {
    try {
      const [data, robotData] = await Promise.all([
        getTasks(),
        getRobots().catch(() => []),
      ]);

      setTasks(data);
      if (Array.isArray(robotData)) setRobots(robotData);
      setError(null);
    } catch (err) {
      console.error(
        'Không thể tải nhiệm vụ:',
        err
      );

      setError(err.message);
    } finally {
      setLoading(false);
    }
  }, []);


  useEffect(() => {
    loadTasks();

    const unsubscribe = subscribeRealtime((message) => {
      if (message.type === 'ROBOT_STATUS_UPDATED' && message.data) {
        setRobots((current) => {
          const exists = current.some((robot) => robot.id === message.data.id);
          return exists
            ? current.map((robot) => (robot.id === message.data.id ? message.data : robot))
            : [...current, message.data];
        });
        return;
      }
      if (message.type !== 'TASK_UPDATED') {
        return;
      }

      setTasks((current) => {
        const exists = current.some(
          (task) => task.id === message.data.id
        );

        return exists
          ? current.map((task) =>
            task.id === message.data.id
              ? message.data
              : task
          )
          : [...current, message.data];
      });
    });

    const unsubscribeStatus = subscribeRealtimeStatus(
      (online, isReconnect) => {
        if (online && isReconnect) {
          loadTasks();
        }
      }
    );

    return () => {
      unsubscribe();
      unsubscribeStatus();
    };
  }, [loadTasks]);


  async function handlePauseResume(task) {
    try {
      setActionTaskId(task.id);

      const updated = task.is_paused
        ? await resumeTask(task.id)
        : await pauseTask(task.id);

      setTasks((current) =>
        current.map((item) =>
          item.id === updated.id
            ? updated
            : item
        )
      );
    } catch (err) {
      console.error(err);

      window.alert(
        `Không thể cập nhật nhiệm vụ: ${err.message}`
      );
    } finally {
      setActionTaskId(null);
    }
  }


  async function handleStart(task) {
    try {
      setActionTaskId(task.id);
      const updated = await startTask(task.id);
      setTasks((current) => current.map((item) => (
        item.id === updated.id ? updated : item
      )));
    } catch (err) {
      console.error(err);
      window.alert(`Không thể bắt đầu task: ${err.message}`);
    } finally {
      setActionTaskId(null);
    }
  }


  async function handleCancel(task) {
    const confirmed = window.confirm(
      `Bạn có chắc muốn yêu cầu hủy ${task.task_code}?`
    );

    if (!confirmed) {
      return;
    }

    try {
      setActionTaskId(task.id);

      const updated = await cancelTask(task.id);

      setTasks((current) =>
        current.map((item) =>
          item.id === updated.id
            ? updated
            : item
        )
      );
    } catch (err) {
      console.error(err);

      window.alert(
        `Không thể yêu cầu hủy nhiệm vụ: ${err.message}`
      );
    } finally {
      setActionTaskId(null);
    }
  }


  async function handleConfirm(task, proofType) {
    if (operatorId === null) {
      window.alert('Không có operator để xác nhận.');
      return;
    }

    const imagePath = window.prompt(
      `Nhập image_path cho ${proofType.toLowerCase()} proof:`,
      `/proofs/${task.task_code}-${proofType.toLowerCase()}.jpg`
    );
    if (!imagePath?.trim()) {
      return;
    }

    try {
      setActionTaskId(task.id);
      await createTaskProof(task.id, {
        proof_type: proofType,
        image_path: imagePath.trim(),
        verification_status: 'MANUAL_CONFIRMED',
        confirmed_by: operatorId,
      });
      await loadTasks();
    } catch (err) {
      console.error(err);
      window.alert(`Không thể xác nhận task: ${err.message}`);
    } finally {
      setActionTaskId(null);
    }
  }


  async function handleAiVerify(task, stage) {
    try {
      setActionTaskId(task.id);
      const form = new FormData();
      if (stage === 'PICKUP') {
        form.append('require_unload_verification', 'true');
        const res = await verifyTaskPickup(task.id, form);
        if (res?.message) window.alert(res.message);
      } else {
        form.append('auto_return_home', 'true');
        const res = await verifyTaskUnload(task.id, form);
        if (res?.message) window.alert(res.message);
      }
      await loadTasks();
    } catch (err) {
      console.error(err);
      window.alert(`Không thể quét xác minh AI: ${err.message}`);
    } finally {
      setActionTaskId(null);
    }
  }

  const activeTasks = tasks.filter(
    (task) =>
      !TERMINAL_TASK_STATUSES.has(task.status)
  );
  const runningTasksCount = activeTasks.filter((task) => task.status !== 'WAITING').length;
  const waitingTasksCount = activeTasks.filter((task) => task.status === 'WAITING').length;
  const robotById = new Map(robots.map((r) => [r.id, r]));
  const isRobotOnline = (r) => (
    r.robot_type === 'AMR'
      ? (amrLiveOnline || Boolean(r.status?.online))
      : Boolean(r.status?.online)
  );


  return (
    <section className="panel active-tasks-panel">
      <div className="section-header">
        <div className="section-title-group">
          <span className="section-indicator section-indicator--orange" />

          <h2>Nhiệm vụ đang chạy</h2>

          <span className="section-meta section-meta--green">
            {waitingTasksCount > 0
              ? `${runningTasksCount} đang thực hiện · ${waitingTasksCount} đang chờ`
              : `${runningTasksCount} đang thực hiện`}
          </span>
        </div>

        <span className="section-caption">
          Vòng đời & Tiến độ
        </span>
      </div>


      <div className="task-table-wrap">
        <table className="task-table">
          <thead>
            <tr>
              <th>ID</th>
              <th>Sản phẩm</th>
              <th>Robot</th>
              <th>Điểm lấy hàng</th>
              <th>Điểm đến</th>
              <th>Trạng thái</th>
              <th>Tiến độ</th>
              <th>ETA</th>

              <th className="text-right">
                Thao tác
              </th>
            </tr>
          </thead>


          <tbody>
            {loading && (
              <tr>
                <td colSpan="9">
                  Đang tải nhiệm vụ...
                </td>
              </tr>
            )}


            {!loading && error && (
              <tr>
                <td colSpan="9">
                  Không thể tải nhiệm vụ: {error}
                </td>
              </tr>
            )}


            {!loading &&
              !error &&
              activeTasks.length === 0 && (
                <tr>
                  <td colSpan="9">
                    Hiện không có nhiệm vụ đang thực hiện.
                  </td>
                </tr>
              )}


            {!loading &&
              !error &&
              activeTasks.map((task) => {
                const view =
                  buildTaskViewModel(task);

                const isProcessing =
                  actionTaskId === task.id;

                return (
                  <tr key={task.id}>
                    <td className="task-id">
                      {task.task_code}
                    </td>


                    <td>
                      {task.product_code}{' '}
                      {task.product_name}
                    </td>


                    <td>
                      <span
                        className={
                          `robot-cell robot-cell--${view.robotTone}`
                        }
                      >
                        <span aria-hidden="true">
                          {view.marker}
                        </span>{' '}

                        {task.robot_code ??
                          'Chưa gán'}
                      </span>
                    </td>


                    <td>
                      {task.pickup_location_code}
                    </td>


                    <td>
                      {task.dropoff_location_code}
                    </td>


                    <td
                      className={
                        `stage-text stage-text--${view.stageTone}`
                      }
                    >
                      {view.stage}
                    </td>


                    <td>
                      <div className="progress-cell">
                        <div
                          className="progress-track"
                          aria-hidden="true"
                        >
                          <div
                            className="progress-bar"
                            style={{
                              width:
                                `${task.progress}%`,
                            }}
                          />
                        </div>

                        <strong>
                          {task.progress}%
                        </strong>
                      </div>
                    </td>


                    <td className="eta-cell">
                      —
                    </td>


                    <td className="text-right">
                      <div className="task-actions">
                        {task.status === 'WAITING' ? (
                          (() => {
                            const assignedRobot = task.robot_id !== null ? robotById.get(task.robot_id) : null;
                            const assignedOffline = Boolean(assignedRobot && !isRobotOnline(assignedRobot));
                            return (
                              <button
                                className="primary-button"
                                type="button"
                                disabled={
                                  isProcessing ||
                                  task.robot_id === null ||
                                  assignedOffline
                                }
                                title={
                                  task.robot_id === null
                                    ? 'Chưa gán robot cho nhiệm vụ'
                                    : (assignedOffline ? `${task.robot_code || 'Robot'} đang ngoại tuyến` : 'Bắt đầu nhiệm vụ')
                                }
                                onClick={() => handleStart(task)}
                              >
                                {isProcessing ? '...' : 'START'}
                              </button>
                            );
                          })()
                        ) : task.status === 'MOVING_TO_PICKUP' ||
                            task.status === 'TRANSPORTING' ? (
                          <button
                            className="secondary-button"
                            type="button"
                            disabled={
                              isProcessing ||
                              task.cancel_requested
                            }
                            onClick={() =>
                              handlePauseResume(task)
                            }
                          >
                            {isProcessing
                              ? '...'
                              : task.is_paused
                                ? 'Tiếp tục'
                                : 'Dừng'}
                          </button>
                        ) : task.status === 'ARRIVED_AT_PICKUP' ? (
                          (() => {
                            const assignedRobot = task.robot_id !== null ? robotById.get(task.robot_id) : null;
                            if (assignedRobot?.robot_type === 'LINE') {
                              return (
                                <button
                                  className="primary-button"
                                  type="button"
                                  disabled={isProcessing || operatorId === null}
                                  onClick={() => handleConfirm(task, 'PICKUP')}
                                >
                                  Xác nhận lấy hàng
                                </button>
                              );
                            }
                            return (
                              <>
                                <button
                                  className="primary-button"
                                  type="button"
                                  disabled={isProcessing}
                                  onClick={() => handleAiVerify(task, 'PICKUP')}
                                >
                                  {isProcessing ? '...' : 'Quét AI nhận hàng'}
                                </button>
                                {onOpenCamera && (
                                  <button
                                    className="secondary-button"
                                    type="button"
                                    onClick={() => onOpenCamera(task.robot_code)}
                                  >
                                    Camera AI
                                  </button>
                                )}
                              </>
                            );
                          })()
                        ) : task.status === 'ARRIVED_AT_DELIVERY' ? (
                          (() => {
                            const assignedRobot = task.robot_id !== null ? robotById.get(task.robot_id) : null;
                            if (assignedRobot?.robot_type === 'LINE') {
                              return (
                                <button
                                  className="primary-button"
                                  type="button"
                                  disabled={isProcessing || operatorId === null}
                                  onClick={() => handleConfirm(task, 'DELIVERY')}
                                >
                                  Xác nhận giao hàng
                                </button>
                              );
                            }
                            return (
                              <>
                                <button
                                  className="primary-button"
                                  type="button"
                                  disabled={isProcessing}
                                  onClick={() => handleAiVerify(task, 'DELIVERY')}
                                >
                                  {isProcessing ? '...' : 'Quét AI dỡ hàng'}
                                </button>
                                {onOpenCamera && (
                                  <button
                                    className="secondary-button"
                                    type="button"
                                    onClick={() => onOpenCamera(task.robot_code)}
                                  >
                                    Camera AI
                                  </button>
                                )}
                              </>
                            );
                          })()
                        ) : null}


                        <button
                          className="danger-outline-button"
                          type="button"
                          disabled={
                            isProcessing ||
                            task.cancel_requested
                          }
                          onClick={() =>
                            handleCancel(task)
                          }
                        >
                          {task.cancel_requested
                            ? 'Đang hủy'
                            : 'Hủy'}
                        </button>
                      </div>
                    </td>
                  </tr>
                );
              })}
          </tbody>
        </table>
      </div>
    </section>
  );
}


function buildTaskViewModel(task) {
  const stageInfo =
    TASK_STAGE_MAP[task.status] ?? {
      label: task.status,
      step: null,
      tone: 'amber',
    };


  let stage = stageInfo.label;
  let stageTone = stageInfo.tone;


  if (stageInfo.step !== null) {
    stage += ` (Bước ${stageInfo.step}/8)`;
  }


  if (task.is_paused) {
    stage = 'Tạm dừng';
    stageTone = 'amber';
  }


  if (task.cancel_requested) {
    stage = 'Đang chờ hủy an toàn';
    stageTone = 'amber';
  }


  const isLineRobot =
    task.robot_code?.startsWith('LINE');


  return {
    marker: isLineRobot
      ? '◇'
      : '○',

    robotTone: isLineRobot
      ? 'green'
      : 'orange',

    stage,
    stageTone,
  };
}
