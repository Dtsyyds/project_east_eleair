# Command diagnostics and the existing stream counters in a single snapshot.
EddyStatus status
EddyCommand request
# idle, ok, device_error, timeout, write_error, disconnected, invalid
string outcome
# Operator setting requests and the last confirmed readbacks are independent.
bool amplitude_requested
uint32 requested_amplitude
bool frequency_requested
uint32 requested_frequency
bool amplitude_confirmed
bool frequency_confirmed
bool receive_only
uint32 command_timeout_ms
uint64 received_bytes
uint64 discarded_serial_bytes
