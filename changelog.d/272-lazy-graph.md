- **Changed:** the web UI loads the Graph page's code the first time the
  page is opened (#272). Cytoscape and ELK, which no other page uses, used
  to load with every page: a first load with an empty cache fetched 742 kB
  of static files, and now fetches 129 kB unless the Graph page is opened.
