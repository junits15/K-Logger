#pragma once

// Marks a file as firmware for this logger on this board. A logger refuses an update with any other
// name, so change it only for a board that cannot run the same firmware. At most 31 characters.
#define FIRMWARE_NAME "K-Logger JC2432W328C"
