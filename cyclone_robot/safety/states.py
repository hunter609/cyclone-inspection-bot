"""Règle de décision de l'état de sûreté (pure, testée sans ROS)."""

SCAN_TIMEOUT = 1.0      # s (temps simulé) sans mesure LiDAR avant arrêt
MAX_VARIANCE = 1.0      # m² : var(x) + var(y) au-delà de laquelle la localisation est perdue

OK, SENSOR_LOSS, LOCALIZATION_LOST = 'OK', 'SENSOR_LOSS', 'LOCALIZATION_LOST'


def safety_state(now, last_scan, variance):
    """Le capteur prime : sans LiDAR, la localisation ne peut de toute façon plus être corrigée."""
    if now - last_scan > SCAN_TIMEOUT:
        return SENSOR_LOSS
    if variance > MAX_VARIANCE:
        return LOCALIZATION_LOST
    return OK
