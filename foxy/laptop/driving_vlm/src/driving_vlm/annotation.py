"""Validation helpers for human-reviewed driving event annotations.

Observations describe evidence. Interpretations classify the driving outcome.
Cause hypotheses remain explicitly separate and may be unconfirmed.
"""

from copy import deepcopy

from .schema import FAILURE_TYPES

REVIEW_STATUSES = ("needs_review", "reviewed", "rejected")
CONFIDENCE_LEVELS = ("low", "medium", "high")
CAUSE_STATUSES = ("unconfirmed", "supported", "rejected")


def validate_annotation(event):
    """Return a list of human-readable validation errors; never infer labels."""
    errors = []
    if not isinstance(event, dict):
        return ["annotation must be a JSON object"]

    if not str(event.get("event_id", "")).strip():
        errors.append("event_id is required")

    review_status = event.get("review_status", "needs_review")
    if review_status not in REVIEW_STATUSES:
        errors.append("review_status must be one of {}".format(REVIEW_STATUSES))

    failure_type = event.get("failure_type", "unknown")
    if failure_type not in FAILURE_TYPES:
        errors.append("failure_type must be one of {}".format(FAILURE_TYPES))

    observation = event.get("observation", [])
    if not isinstance(observation, list):
        errors.append("observation must be a list")
    else:
        for index, item in enumerate(observation):
            if not isinstance(item, dict):
                errors.append("observation[{}] must be an object".format(index))
                continue
            if not str(item.get("source", "")).strip():
                errors.append("observation[{}].source is required".format(index))
            if not str(item.get("description", "")).strip():
                errors.append("observation[{}].description is required".format(index))

    evidence = event.get("evidence", [])
    if not isinstance(evidence, list):
        errors.append("evidence must be a list")

    causes = event.get("cause_hypotheses", [])
    if not isinstance(causes, list):
        errors.append("cause_hypotheses must be a list")
    else:
        for index, cause in enumerate(causes):
            if not isinstance(cause, dict):
                errors.append("cause_hypotheses[{}] must be an object".format(index))
                continue
            if not str(cause.get("cause", "")).strip():
                errors.append("cause_hypotheses[{}].cause is required".format(index))
            if cause.get("status") not in CAUSE_STATUSES:
                errors.append(
                    "cause_hypotheses[{}].status must be one of {}".format(
                        index, CAUSE_STATUSES)
                )

    if review_status == "reviewed":
        if failure_type == "unknown":
            errors.append("reviewed annotations require a known failure_type")
        if not str(event.get("explanation", "")).strip():
            errors.append("reviewed annotations require an explanation")
        if not observation:
            errors.append("reviewed annotations require at least one observation")
        if not evidence:
            errors.append("reviewed annotations require at least one evidence item")

    confidence = event.get("confidence")
    if confidence is not None and confidence not in CONFIDENCE_LEVELS:
        errors.append("confidence must be one of {}".format(CONFIDENCE_LEVELS))

    return errors


def review_event(event, failure_type, observation, evidence,
                 cause_hypotheses=None, explanation="", confidence="medium",
                 reviewer=None):
    """Return a reviewed copy after validating all supplied human annotations."""
    reviewed = deepcopy(event)
    reviewed.update({
        "review_status": "reviewed",
        "failure_type": failure_type,
        "observation": observation,
        "evidence": evidence,
        "cause_hypotheses": cause_hypotheses or [],
        "explanation": explanation,
        "confidence": confidence,
    })
    if reviewer:
        reviewed["reviewer"] = reviewer
    errors = validate_annotation(reviewed)
    if errors:
        raise ValueError("Invalid reviewed annotation: " + "; ".join(errors))
    return reviewed
