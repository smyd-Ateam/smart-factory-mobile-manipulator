cd ~/smart-factory-mobile-manipulator
O=~/scratch/team_render
git show origin/feat/navigation-chassis-update:src/mm_navigation/maps/test_room.pgm > $O/test_room.pgm
git show origin/feat/navigation-chassis-update:src/mm_navigation/maps/test_room.yaml > $O/test_room.yaml
python3 /mnt/c/Users/cwq83/AppData/Local/Temp/claude/s/549141306347/scratchpad/render/figs_team.py \
  /mnt/c/Users/cwq83/AppData/Local/Temp/claude/s/549141306347/scratchpad/deck/img $O/test_room.pgm $O/test_room.yaml
