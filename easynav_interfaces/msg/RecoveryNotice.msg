# What the part of the recovery system that runs in real time tells the part that decides:
# a mitigation ended, or it asks for something only the other can do.

uint8 MITIGATION_ENDED=0  # `episode` ended with `result`
uint8 CANCEL_MISSION=1    # abort the mission
uint8 SHUTDOWN=2          # terminate EasyNav, because of `text`

uint8 SUCCEEDED=1
uint8 FAILED=2

uint8 kind
uint64 episode
uint8 result
string text
