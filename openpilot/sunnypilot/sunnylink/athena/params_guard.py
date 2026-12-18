"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# Parameters that should never be remotely modified
BLOCKED_PARAMS = {
  "AdbEnabled",
  "BluetoothAllowed",
  "BluetoothEnabled",
  "CompletedSunnylinkConsentVersion",
  "CompletedTrainingVersion",
  "DoReboot",  # manager exits at once, even onroad
  "DoShutdown",
  "DoUninstall",
  "GithubUsername",  # Could grant SSH access
  "GithubSshKeys",   # Direct SSH key injection
  "HasAcceptedTerms",
  "HasAcceptedTermsSP",
  "OnroadCycleRequested",      # Prevent remote cycle trigger
  "ParamsVersion",         # Device-managed version counter
  "TurnPilotModelStatus",  # TurnPilot: modeld's desire helper is its only writer; navd acts on it. Reads stay allowed.
  "TurnPilotNavMigrated",  # TurnPilot: navd's one-time migration flag; process_config gates navd on it. Reads stay allowed.
  "TurnPilotNavStatus",    # TurnPilot: navd is its only writer; a restarted navd reads it back. Reads stay allowed.
  "TurnPilotNnlcMigrated",  # TurnPilot: navd's one-time NNLC flag; set only once a car NNLC runs on is seen. Reads stay allowed.
}


def is_local_param(key: str) -> bool:
  return key.startswith("SunnylinkLocal")
