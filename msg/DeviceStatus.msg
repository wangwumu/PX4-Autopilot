uint64 timestamp		# time since system start (microseconds)
uint32 timestamp_ms		# PX4 uptime at generation, milliseconds (wraps at 49.7 days)
uint8[11] dev_status		# 29 device classes x 3 bit, packed little-endian (01 §2.6)
uint32 manifest_version		# DEV_MANIFEST_VER; 0 = not configured
uint16 notify_seq		# SUMMARY sequence, starts at 1 and wraps
uint8 flags			# bit0 FULL_SNAPSHOT, bit1 CHANGE_EVENT, bit2 MANIFEST_CHANGED
