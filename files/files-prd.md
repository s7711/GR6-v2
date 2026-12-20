# files

A read-only file browser over the repo folder on the machine it runs on
(`~/share/GR6-v2` on hassel), added 2026-12-20. Ben couldn't always see
files on the robot from his desktop (that time: a bird's-eye picture in
`obstacle-geometry/data/birdseye/`), so this shows them in a browser.

- One page, **Browse**: breadcrumbs from the repo root, folders first,
  then files with size and modified time, and a filter box for the current
  folder. The folder is in the URL (`#/obstacle-geometry/data/birdseye`),
  so the browser's back button and bookmarks work.
- Clicking a file opens it in a new tab at `/raw/<path>`: pictures, PDFs
  and SVGs as themselves; text-like files (`.txt .md .py .json .jsonl
  .yaml .log .csv ...`, and `.html` as source) as plain text so the
  browser shows them rather than offering a download; anything else as
  `application/octet-stream`. The ⬇ link (`?download=1`) always
  downloads.
- Hidden entries (names starting with a dot, e.g. `.git`) aren't listed.
  Nothing outside the root can be listed or fetched: `..`, absolute
  paths and symlinks that point out of the root are refused (and the
  latter aren't listed).
- A folder lists at most 5000 entries (a recording's `frames/` holds
  ~10 000 pictures) and says how many there are in all.
- Never writes, deletes or renames anything. LAN only, like every other
  service: it can show private data (recordings, config.yaml), which is
  why it is not exposed beyond the robot's network.

Port 8017, unit `robot-files.service`, started by hand like everything
but the manager.
