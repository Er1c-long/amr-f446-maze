"""Wire protocol matching firmware/app_notes.txt; no serial or GUI dependency."""
import math

POSE_FIELDS = ('tick_ms','x_mm','y_mm','theta_mrad','state','fault',
               'target_x_mm','target_y_mm','imu_samples','lidar_points',
               'lidar_drop','control_late','control_us_max','imu_missed')

DIAG_FIELDS = ('tick_ms','control','imu','lidar','bluetooth','planner','oled','telemetry',
               'lidar_blocks','cmd_taken','path_sent','path_taken','imu_locks','oled_locks',
               'i2c_wait_us_max','cmd_drop','path_overflow')

def parse_line(line):
    fields = line.strip().split(',')
    if fields[0] == 'D' and len(fields) == len(DIAG_FIELDS)+1:
        counts = [int(v) for v in fields[1:]]
        if any(v < 0 or v > 0xffffffff for v in counts):
            raise ValueError('Invalid diagnostics counter')
        return 'D', dict(zip(DIAG_FIELDS, counts))
    if fields[0] == 'E' and len(fields) == 6:
        return 'E', tuple(int(v) for v in fields[1:])
    if fields[0] == 'P' and len(fields) == 15:
        values = [int(v) for v in fields[1:]]
        if values[4] not in range(4) or values[5] < 0:
            raise ValueError('Invalid state or fault mask')
        return 'P', dict(zip(POSE_FIELDS, values))
    if fields[0] == 'L' and len(fields) == 38:
        start = int(fields[1]); distances = [int(v) for v in fields[2:]]
        if start not in range(0,360,36) or any(v < 0 or v > 65535 for v in distances):
            raise ValueError('Invalid scan sector')
        return 'L', (start, distances)
    raise ValueError('Unknown or incomplete frame')

def goto_command(x, y):
    x, y = float(x), float(y)
    if not all(math.isfinite(v) and abs(v) <= 2 for v in (x,y)):
        raise ValueError('目标必须为 -2 至 +2 米之间的有限数值')
    return f'GOTO {x:.4f} {y:.4f}\n'.encode('ascii')
