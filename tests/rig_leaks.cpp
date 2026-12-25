// What LeakSanitizer is not to report. Three of Hamlib's drivers (JRC JST-245, Ten-Tec TT-538 and
// TT-588) keep what rig_init allocates for them: they have no cleanup for rig_cleanup to call.
// Not named by the library, but by the function that sets every radio up to read a default and the
// test's that tries every setting: a connection of ours that is not cleaned up is still found.

// NOLINTBEGIN(bugprone-reserved-identifier,readability-identifier-naming): the sanitizer's own name
extern "C" const char* __lsan_default_suppressions();
extern "C" const char* __lsan_default_suppressions() {
    return "leak:rig::*defaultOf\nleak:rig::*taken\n";
}
// NOLINTEND(bugprone-reserved-identifier,readability-identifier-naming)
