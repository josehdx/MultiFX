from platformio.test.result import TestCase, TestStatus
from platformio.test.runners.base import TestRunnerBase


class CustomTestRunner(TestRunnerBase):
    def on_testing_line_output(self, line):
        super().on_testing_line_output(line)
        stripped = line.strip()
        if not stripped:
            return
        if "[PASS]" in stripped or stripped.startswith("PASS"):
            name = stripped.replace("[PASS]", "").strip(" :-") or "native_test_case"
            self.test_suite.add_case(
                TestCase(name=name, status=TestStatus.PASSED, stdout=stripped)
            )
        elif "[FAIL]" in stripped or stripped.startswith("FAIL"):
            name = stripped.replace("[FAIL]", "").strip(" :-") or "native_test_case"
            self.test_suite.add_case(
                TestCase(name=name, status=TestStatus.FAILED, stdout=stripped)
            )
