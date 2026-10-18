#ifndef COMMAND_MAILBOX_H2S_H
#define COMMAND_MAILBOX_H2S_H

#include "mailbox.h"
#include "command.h"

/** The latest command from the network task(s) for the control loop */
using CommandMailbox = Mailbox<Control::Command>;

#endif
