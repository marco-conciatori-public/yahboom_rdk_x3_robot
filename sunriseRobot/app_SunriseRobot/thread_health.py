"""
Thin shim over the shared thread health registry in robot_link.

The real implementation lives in robot_link/thread_health.py (shared with the Jetson main app via the git
submodule; how threads report and what the states mean is documented there). This module is kept so the
existing ``import thread_health`` / ``thread_health.beat()`` call sites keep working unchanged. Importing it reads
this app's thresholds, configs/thread_health.yaml.
"""

import global_constants as gc
from robot_link import thread_health as _shared
# re-exported for callers
from robot_link.thread_health import (  # noqa: F401
    STATE_OK, STATE_WARNING, STATE_ERROR, STATE_STOPPED, ThreadHealthRegistry, registry,
    register, beat, report_exception, record_exception, mark_stopped, snapshot, summary, start_monitor,
)

_shared.configure(yaml_path=gc.CONFIG_FOLDER_PATH + 'thread_health.yaml')
