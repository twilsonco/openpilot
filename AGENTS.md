# Agent Instructions

## Project Info

This a fork of OpenPilot, an open-source driving agent that enables autonomous driving capabilities for supported vehicles. This fork concentrates on GM vehicles, specifically the Chevy Volt.

## Relevant Directories/Files

When exploring the codebase, the following directories and files are particularly relevant for understanding and modifying the GM vehicle support and the control logic.

- `selfdrive/`
  - `.../car/gm/*`
  - `.../controls/`
    - `.../controlsd.py`
    - `.../plannerd.py`
    - `.../radard.py`
    - `.../lib/`
      - `.../events.py`
      - `.../lane_planner.py`
      - `.../latcontrol_torque.py`
      - `.../lateral_planner.py`
      - `.../lead_mpc.py`
      - `.../long_mpc.py`
      - `.../longitudinal_planner.py`
      - `.../rader_helpers.py`
      - `.../speed_limit_helpers.py`
      - `.../turn_speed_controller.py`
      - `.../vision_turn_controller.py`
  - `.../ui/`
    - `.../main.cc`
    - `.../paint.cc`
    - `.../ui.cc`
    - `.../ui.h`
    - `.../qt/`
      - `.../home.cc`
      - `.../home.h`
      - `.../onroad.cc`
      - `.../onroad.h`
      - `.../offroad/`
        - `.../settings.cc`
        - `.../settings.h`