# One tracked obstacle: one mode per motion hypothesis. Every front end of this framework writes exactly one mode.
int32 id
uint8 STATUS_TENTATIVE=0
uint8 STATUS_CONFIRMED=1
uint8 STATUS_COASTING=2
uint8 status
bool mover                  # the obstacle moves (every front end writes true)
float32 existence           # existence probability in [0,1]; the adapter exports tracks with existence > 0 (every front end writes 1)
float32 radius              # [m] footprint radius
float32 z                   # [m] centroid height in odom
float32 height              # [m] height
float64 last_update         # [s] sensor time of the last associated measurement
ScotTrackMode[] modes
# association-ambiguity fields (reserved: the adapter does not read them; the front ends write -1, 0, 0, 0)
int32 episode_id            # -1 if not in an ambiguity episode
float32 ambiguity_mass      # a_C = 1 - max_h w_h of this track's gating cluster (0 if unambiguous)
int32 n_candidates          # detections inside this track's gate this frame
float32 appearance_margin   # appearance log-likelihood-ratio margin
