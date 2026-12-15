#!/bin/zsh
# Runs queue lines one at a time (4 threads, niced): the ref queue, then the main batch's tail.
cd /private/tmp/claude-501/s/488266936879/scratchpad/bottom_study/final_ref
while read -r line; do ./one.sh ${=line} < /dev/null; done < queue2.txt
cd ../final
while read -r line; do BIN=/private/tmp/claude-501/s/488266936879/scratchpad/wt-bottom-study/build/tools/bottom_study OUTDIR=. ../final_ref/one.sh ${=line} < /dev/null; done < ../final_ref/queue_main.txt
echo QUEUE DONE
