uint8 CURRENT_SCHEMA_VERSION=2
string PHASE_ACCEPTED=accepted
string PHASE_EXECUTING=executing
string PHASE_CANCELING=canceling
string PHASE_FINISHED=finished
string PHASE_REJECTED=rejected

uint8 schema_version
string request_id
# Launch-selected nav_mode and the submitted command kind.
string mode
string kind
# accepted / executing / canceling / finished / rejected
string phase
# Empty until terminal; otherwise a machine-readable outcome code.
string outcome
string message
# Only the metrics selected by kind may be populated.
task_interfaces/ExploreIndoorMetrics indoor_explore
task_interfaces/RoadNetworkMetrics road_network
