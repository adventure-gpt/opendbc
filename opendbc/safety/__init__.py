# constants from can.h
DLC_TO_LEN = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64]
LEN_TO_DLC = {length: dlc for (dlc, length) in enumerate(DLC_TO_LEN)}


class ALTERNATIVE_EXPERIENCE:
  DEFAULT = 0
  RAISE_LONGITUDINAL_LIMITS_TO_ISO_MAX = 8
  ALLOW_AEB = 16
  # WhiskersPilot, hyundai.h only: all 16 bits of Hyundai's safety parameter are in use. Kept clear of the bits upstream is likely to use next
  HYUNDAI_EVERY_9TH_SPEED_REAL = 4096
  HYUNDAI_EVERY_19TH_SPEED_REAL = 8192
