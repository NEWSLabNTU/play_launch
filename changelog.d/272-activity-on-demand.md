- **Changed:** each member's stderr activity reaches the web UI only while
  the Nodes or Launch page is shown (#272). The activity icon, its stderr
  preview and the "Last Activity" sort read it, and only those pages show
  them. It moved off the global stream `/api/state/updates` onto
  `/api/activity/stream`, which those pages open while visible; each
  connection starts with every member. With 60 nodes that log once a second,
  the global stream fell from about 29.4 kB/s to about 0.2 kB/s on every
  page; on the Nodes and Launch pages the activity is the same as before.
