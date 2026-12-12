#pragma once

// CAN receive, CAN health and RPM output tasks.
// Call from setup() once CAN and the output timer are initialised.
void startCoreTasks();

// Settings persistence and WiFi housekeeping tasks.
// Call from setup() after WiFi / the web UI are up.
void startServiceTasks();
