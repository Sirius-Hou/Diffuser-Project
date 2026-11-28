"""gym 0.18.0 gym/utils/seeding.py (MIT), so env.seed(s) gives the same RandomState as the original."""
import hashlib
import os
import struct

import numpy as np


def np_random(seed=None):
    if seed is not None and not (isinstance(seed, int) and 0 <= seed):
        raise ValueError(f'Seed must be a non-negative integer or omitted, not {seed}')
    seed = create_seed(seed)
    rng = np.random.RandomState()
    rng.seed(_int_list_from_bigint(hash_seed(seed)))
    return rng, seed


def hash_seed(seed=None, max_bytes=8):
    if seed is None:
        seed = create_seed(max_bytes=max_bytes)
    h = hashlib.sha512(str(seed).encode('utf8')).digest()
    return _bigint_from_bytes(h[:max_bytes])


def create_seed(a=None, max_bytes=8):
    if a is None:
        a = _bigint_from_bytes(os.urandom(max_bytes))
    elif isinstance(a, str):
        a = a.encode('utf8')
        a += hashlib.sha512(a).digest()
        a = _bigint_from_bytes(a[:max_bytes])
    elif isinstance(a, int):
        a = a % 2 ** (8 * max_bytes)
    else:
        raise ValueError(f'Invalid type for seed: {type(a)} ({a})')
    return a


def _bigint_from_bytes(b):
    sizeof_int = 4
    padding = sizeof_int - len(b) % sizeof_int
    b += b'\0' * padding
    unpacked = struct.unpack('{}I'.format(len(b) // sizeof_int), b)
    return sum(2 ** (sizeof_int * 8 * i) * v for i, v in enumerate(unpacked))


def _int_list_from_bigint(bigint):
    if bigint < 0:
        raise ValueError(f'Seed must be non-negative, not {bigint}')
    if bigint == 0:
        return [0]
    ints = []
    while bigint > 0:
        bigint, mod = divmod(bigint, 2 ** 32)
        ints.append(mod)
    return ints
