# Copyright 2026 Nyanziba
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.


from texnitis_mbf_tools.planner_benchmark import TrialRecord, summarize


def test_summarize_reports_success_rate_and_median_arrival_time():
    records = [
        TrialRecord("astar", 1, True, 10.0, 5.0, 0),
        TrialRecord("astar", 2, False, 12.0, 5.2, 1),
        TrialRecord("kinematic", 1, True, 8.0, 5.1, 0),
        TrialRecord("kinematic", 2, True, 9.0, 5.0, 0),
    ]

    result = summarize(records)

    assert result["astar"]["success_rate"] == 0.5
    assert result["astar"]["median_arrival_time_s"] == 10.0
    assert result["kinematic"]["median_arrival_time_s"] == 8.5


def test_summarize_does_not_treat_failed_trial_as_fast_arrival():
    records = [TrialRecord("astar", 1, False, 0.1, 0.0, 50)]

    result = summarize(records)

    assert result["astar"]["median_arrival_time_s"] is None


def test_summarize_empty_input_is_empty():
    assert summarize([]) == {}
