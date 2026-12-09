class _M:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class FollowJointTrajectory:
    class Goal(_M):
        pass

    class Result(_M):
        pass
