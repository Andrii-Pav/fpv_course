#!/bin/bash
cd "$(dirname "$0")/../src/fpv_course" || exit 1
python3 -m pytest test -v \
    --cov=fpv_course.grid_map --cov=fpv_course.planner \
    --cov=fpv_course.path_tools --cov=fpv_course.route \
    --cov=fpv_course.safety --cov=fpv_course.metrics \
    --cov-report=term-missing
