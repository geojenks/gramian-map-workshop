@echo off
set PYTHONIOENCODING=utf-8
set OMP_NUM_THREADS=1
cd /d C:\Users\geo\Documents\Projects\gramian-map-workshop
C:\Users\geo\Documents\Projects\ARIA\sim_project\inhand\Scripts\python.exe -u tools\two_pneunet_fingers_human_like_mounting_contact_anywhere_on_tip_reach_check_21nov.py --sim-project C:/Users/geo/Documents/Projects/ARIA/sim_project --gramian-map C:/Users/geo/Documents/Projects/ARIA/Gramain_extraction/gramian_map --workers 4 --contact finger > outputs/two_pneunet_fingers_human_like_mounting_contact_anywhere_on_tip_21nov\fit_log_finger.txt 2>&1
