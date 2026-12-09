import types

class _M:
    def __init__(self, **kw):
        self.__dict__.update(kw)
    def __getattr__(self, k):
        if k.startswith('__'): raise AttributeError(k)
        v = _M(); setattr(self, k, v); return v

class WrenchStamped(_M):
    pass

