# A one-element array of each primitive kind, at the root, in nested messages and in elements:
# T[1] is an array of one, as T[N] is an array of N.
float32 scalar
float32[1] value
float32[2] pair
bool[1] flag
byte[1] raw
char[1] letter
int64[1] big
string[1] label
OnePart part
OnePart[1] part_one
OnePart[] parts
OneItem[1] items
OneItem[] item_seq
float32[] seq
