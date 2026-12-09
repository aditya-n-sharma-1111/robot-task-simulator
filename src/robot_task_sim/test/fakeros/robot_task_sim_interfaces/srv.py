class _M:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class _Srv:
    class Request(_M):
        pass

    class Response(_M):
        pass


class RunStage(_Srv):
    class Request(_M):
        pass

    class Response(_M):
        pass


class RunStudy(_Srv):
    class Request(_M):
        pass

    class Response(_M):
        pass
