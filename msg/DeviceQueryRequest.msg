uint64 timestamp		# time since system start (microseconds), set on reception
uint8 device_code		# device class code (001..202)
uint8 instance			# 0..N-1, or 0xFF for all instances
uint16 query_id			# request correlation id; must be non-zero for multi-page results
uint8 req_flags

uint8 ORB_QUEUE_LENGTH = 16	# burst of per-class queries after a SUMMARY change must not be dropped			# reserved, v1 must be 0
