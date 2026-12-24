import sys
a = open(sys.argv[1], 'rb').read(); b = open(sys.argv[2], 'rb').read()
diff = [(i // 160, i % 160, a[i], b[i]) for i in range(25600) if (a[i] & 127) != (b[i] & 127)]
print('pixels different:', len(diff))
rows = sorted(set(d[0] for d in diff))
print('rows:', rows[:40], '...' if len(rows) > 40 else '')
from collections import Counter
print('pairs (ref,player):', Counter((d[2], d[3]) for d in diff).most_common(8))
