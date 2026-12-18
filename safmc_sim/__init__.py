"""SAFMC 2027 Category Swarm simulator (see README.md)."""
import os as _os

# The simulator works on many small arrays. Multi-threaded BLAS only adds overhead
# there, and with several worker processes it oversubscribes the CPU (measured: a
# 2-worker recording ran ~9x slower). Set before numpy is first imported; an
# explicit value in the environment still wins.
for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    _os.environ.setdefault(_v, "1")

__version__ = "0.2.0"
