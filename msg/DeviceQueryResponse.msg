uint64 timestamp		# time since system start (microseconds)
uint32 timestamp_ms		# PX4 uptime at response generation, milliseconds
uint16 query_id			# request correlation id
uint8 device_code		# device class code (001..202)
uint8 result			# 0 OK, 1 unknown code, 2 instance out of range, 3 not configured, 4 internal error, 6 query_id required
uint8 class_status		# class-level 3-bit code (0/1/3/5/7)
uint8 record_format_ver		# record layout version (ESC/comm_link = 2, others = 1)
uint8 record_size		# bytes per record; 0 when count == 0
uint8 count			# total records across pages
uint8 page_index		# 0-based page index
uint8 page_count		# total pages for this response
uint8 page_records		# records in this page
uint8[227] payload		# opaque response payload (15-byte header + records, 03 §5.1)

uint8 ORB_QUEUE_LENGTH = 8	# one entry per page; keeps back-to-back multi-page responses from being overwritten
