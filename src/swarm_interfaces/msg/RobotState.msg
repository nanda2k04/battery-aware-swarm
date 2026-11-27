int32 id
float64 x
float64 y
float64 battery
string state
int32 workload
int32 current_task_id
bool is_active
float64 vx
float64 vy
bool carrying          # holding a load (transport, between pickup and drop-off)
float64 eta            # simulated seconds until the current task is done
float64 progress       # 0..1 through the current task
string task_kind       # pick | transport | scan | restock ('' when no task)
int32 queued_task_id   # next task, claimed while busy (-1 none)
float64 true_drain     # the robot's hidden drain factor - for display/evaluation only, never used by the allocator
float64 drain_est      # filled by the allocator: learned drain estimate (0 = none yet)
int32 drain_n          # missions the estimate is based on
