#include "focaltech_core.h"

#if !FTS_ESDCHECK_EN
int fts_esdcheck_init(struct fts_ts_data *ts_data) { return 0; }
int fts_esdcheck_exit(struct fts_ts_data *ts_data) { return 0; }
int fts_esdcheck_suspend(void) { return 0; }
int fts_esdcheck_resume(void) { return 0; }
int fts_esdcheck_set_intr(bool intr) { return 0; }
#endif

#if !FTS_POINT_REPORT_CHECK_EN
int fts_point_report_check_init(struct fts_ts_data *ts_data) { return 0; }
int fts_point_report_check_exit(struct fts_ts_data *ts_data) { return 0; }
void fts_point_report_check_queue_work(struct fts_ts_data *ts_data) {}
#endif

#if !FTS_TEST_EN
int fts_test_init(struct fts_ts_data *ts_data) { return 0; }
int fts_test_exit(struct fts_ts_data *ts_data) { return 0; }
#endif
