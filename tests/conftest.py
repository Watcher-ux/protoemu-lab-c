import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
for d in (HERE, os.path.join(HERE, "..", "model"), os.path.join(HERE, "..", "asm")):
    sys.path.insert(0, os.path.abspath(d))
