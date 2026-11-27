int32 id
float64 x
float64 y
int32 priority
float64 work_cost
float64 est_energy
string status
int32 assigned_to
string kind            # pick | transport | scan | restock
bool has_drop          # transport: drop-off below is valid
float64 dx
float64 dy
float64 work_time      # simulated seconds of on-site work
int32 handoffs         # times a robot gave this task back
int32 relocated        # times a load was set down part-way
int32 root             # original job id (a relay leg belongs to it)
int32 leg              # relay leg number (1 when not split)
int32 legs
