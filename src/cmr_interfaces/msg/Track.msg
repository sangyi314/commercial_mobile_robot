# State in the parent TrackArray frame. Covariance is row-major.
uint8 TENTATIVE=0
uint8 CONFIRMED=1
uint8 COASTING=2
uint64 track_id
float64[4] state
float64[16] covariance
float64 observation_age_s
uint8 lifecycle
