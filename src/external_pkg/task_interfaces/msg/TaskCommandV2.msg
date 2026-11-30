uint8 CURRENT_SCHEMA_VERSION=2
string KIND_INDOOR_EXPLORE=indoor_explore
string KIND_ROAD_NETWORK=road_network

uint8 schema_version
# Unique command identity; reuse the same ID only for an exact duplicate or cancellation.
string request_id
string kind
bool cancel
# Only the payload selected by kind may be populated. Cancellation has no payload.
task_interfaces/ExploreIndoorTask indoor_explore
task_interfaces/RoadNetworkTask road_network
