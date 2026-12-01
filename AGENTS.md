# Git workflow

After completing and verifying meaningful repository changes, commit the
relevant files and push the current branch to its configured upstream. The
repository owner has authorized routine pushes for this workflow. Keep
unrelated work, local backups, session transcripts, and credentials out of
those commits. Report any push failure and its cause.

# Project continuity

At the start of work in this repository, including after a user says
"continue", read `HANDOFF.md` and the latest section of `PROJECT_STATUS.md`.
Use them as a checkpoint, not proof of the current live simulator state or
as fresh permission to repeat a stopped action. Check current Git and live
state when relevant; follow the user's latest instructions and safety stops.
If a stop requires new approval, ask rather than resume that action.

Keep `HANDOFF.md` short and update it at meaningful milestones, before long
operations, and when stopping or handing over. Record what actually
happened, outstanding work, exact next steps, important limits, and whether
approval is needed. Keep detailed evidence in `PROJECT_STATUS.md` and the
relevant experiment records. An unexpected interruption may prevent an update,
so record progress incrementally.
