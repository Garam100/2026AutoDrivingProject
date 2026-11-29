"""p_fastmedian.py SRC DST : row-wise NaN median by sorting (numpy's nanmedian takes the slow masked-array path
for small rows); same values: NaN sorts last, median = (s[lo] + s[hi]) / 2 over the finite count."""
import sys
src, dst = sys.argv[1], sys.argv[2]
t = open(src).read()


def rep(old, new):
    global t
    assert t.count(old) == 1, old[:70]
    t = t.replace(old, new)


rep("""def fit_visible_square(points,sensor,side):""",
    """def _row_nanmedian(a):
    \"\"\"np.nanmedian(a, axis=1) for 2-D a, without the masked-array path numpy uses for short rows.\"\"\"
    s=np.sort(a,axis=1);c=np.sum(~np.isnan(a),axis=1);r=np.arange(len(a))
    m=(s[r,np.maximum(c-1,0)//2]+s[r,c//2])/2.
    return np.where(c>0,m,np.nan)

def fit_visible_square(points,sensor,side):""")
rep("""        planes=np.column_stack([np.nanmedian(np.where(assignment,xy[:,:,0],np.nan),axis=1),
                                np.nanmedian(np.where(~assignment,xy[:,:,1],np.nan),axis=1)])""",
    """        planes=np.column_stack([_row_nanmedian(np.where(assignment,xy[:,:,0],np.nan)),
                                _row_nanmedian(np.where(~assignment,xy[:,:,1],np.nan))])""")
open(dst, 'w').write(t)
print('patched')
