#!/bin/bash
CNT_NAME="${1:-rad_check_sim_cnt}"
docker exec -it "$CNT_NAME" bash
