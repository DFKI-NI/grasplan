#!/usr/bin/env python3

'''The outcomes of a push-aside (pure, no ROS). The motion server returns only the MOTION ones; the caller that observes the scene
before and after maps EXECUTED_UNVERIFIED to one of SUCCESS .. VERIFICATION_FAILURE with classify(), which never looks at the
arm's result, only at what was measured.'''

import math

SUCCESS = 'SUCCESS'
PARTIAL_SUCCESS = 'PARTIAL_SUCCESS'
NO_DISPLACEMENT = 'NO_DISPLACEMENT'
NO_FEASIBLE_PUSH = 'NO_FEASIBLE_PUSH'
INSUFFICIENT_PERCEPTION = 'INSUFFICIENT_PERCEPTION'
EXECUTION_FAILURE = 'EXECUTION_FAILURE'
VERIFICATION_FAILURE = 'VERIFICATION_FAILURE'
EXECUTED_UNVERIFIED = 'EXECUTED_UNVERIFIED'   # internal: never leaves the Robot API

OUTCOMES = (SUCCESS, PARTIAL_SUCCESS, NO_DISPLACEMENT, NO_FEASIBLE_PUSH, INSUFFICIENT_PERCEPTION, EXECUTION_FAILURE,
            VERIFICATION_FAILURE)
MOTION_OUTCOMES = (NO_FEASIBLE_PUSH, INSUFFICIENT_PERCEPTION, EXECUTION_FAILURE, EXECUTED_UNVERIFIED)

SUCCESS_FRACTION = 0.8        # of the intended length along the push direction
MIN_DISPLACEMENT = 0.02       # m, less than this is no displacement


def classify(motion_outcome, intended_length, observed, along=None, total=None):
    '''the outcome of an executed push: motion_outcome as the action returned it, observed: a new observation found the object
    again, along / total: its measured displacement along the push direction and in total (m)'''
    if motion_outcome != EXECUTED_UNVERIFIED:
        if motion_outcome not in MOTION_OUTCOMES:
            raise ValueError(f'unknown motion outcome {motion_outcome!r}')
        return motion_outcome
    if not (intended_length > 0.0 and math.isfinite(intended_length)):   # no intended push: nothing to compare with
        return EXECUTION_FAILURE
    if not observed or total is None or along is None or not (math.isfinite(total) and math.isfinite(along)):
        return VERIFICATION_FAILURE
    if total < MIN_DISPLACEMENT:
        return NO_DISPLACEMENT
    return SUCCESS if along >= SUCCESS_FRACTION * intended_length - 1e-9 else PARTIAL_SUCCESS
