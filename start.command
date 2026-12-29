#!/bin/sh
# Double-click: serves the demo on http://localhost:8098
cd "$(dirname "$0")/web" && (sleep 1; open http://localhost:8098) & cd "$(dirname "$0")/web" && exec python3 -m http.server 8098 --bind 127.0.0.1
