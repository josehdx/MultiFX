# MultiFX — Project Snapshot (stack=Arduino / PlatformIO, mode=sliced)

## Project Overview & Stack Summary

- **Repository:** `MultiFX`
- **Detected Stack:** `Arduino / PlatformIO` (`arduino`)
- **Tracked/Text Files Scanned:** `467` files (1915.3 KB excluding build/cache/binary/secrets)
- **Top File Types:** `.c` (172), `.h` (114), `.s` (92), `.cpp` (21), `(no ext)` (14), `.md` (13), `.py` (8), `.rst` (7)

## Git Status, Recent Commits & Redacted Env
```

-- git log -n 8 --oneline --
9b0f1cd sync
ed9f6fe sync
9dfe50c fw update
e024156 sync
c996d09 bug_red
68cfdee FW update
01c78a3 automation
208d90b hw list fixed
```

## Project File Tree (Filtered)
```
  .cbmignore                                                        350 bytes
  .gitignore                                                        291 bytes
  AGENTS.md                                                        2725 bytes
  AUDIT_RULES.md                                                  17230 bytes
  CHANGELOG.md                                                     1917 bytes
  CLAUDE.md                                                        1198 bytes
  GEMINI.md                                                        5715 bytes
  HARDWARE_REF.md                                                 10490 bytes
  README.md                                                        4922 bytes
  VERSION.txt                                                         6 bytes
  partitions.csv                                                    304 bytes
  partitions_16MB.csv                                               304 bytes
  platformio.ini                                                   3999 bytes
  include/README                                                   1264 bytes
  include/tft_setup.h                                               642 bytes
  lib/README                                                       1054 bytes
  lib/esp-dsp/.codespellrc                                          115 bytes
  lib/esp-dsp/.gitignore                                            763 bytes
  lib/esp-dsp/.gitlab-ci.yml                                      10619 bytes
  lib/esp-dsp/.pre-commit-config.yaml                               869 bytes
  lib/esp-dsp/CHANGELOG.md                                         4096 bytes
  lib/esp-dsp/CMakeLists.txt                                      13813 bytes
  lib/esp-dsp/CONTRIBUTING.md                                      3329 bytes
  lib/esp-dsp/Kconfig                                              1460 bytes
  lib/esp-dsp/LICENSE                                             11358 bytes
  lib/esp-dsp/README.md                                            5024 bytes
  lib/esp-dsp/build_all.sh                                         2751 bytes
  lib/esp-dsp/component.mk                                         3325 bytes
  lib/esp-dsp/idf_component.yml                                     638 bytes
  lib/esp-dsp/docs/Doxyfile                                        3974 bytes
  lib/esp-dsp/docs/build_bm_table.py                               5585 bytes
  lib/esp-dsp/docs/conf_common.py                                  1168 bytes
  lib/esp-dsp/docs/esp-dsp-benchmarks_template.rst                  661 bytes
  lib/esp-dsp/docs/esp_bm_results.csv                             14250 bytes
  lib/esp-dsp/docs/issue_template.md                               3404 bytes
  lib/esp-dsp/docs/requirements.txt                                 152 bytes
  lib/esp-dsp/docs/utils.sh                                         531 bytes
  lib/esp-dsp/docs/_static/404-page__en.svg                       22431 bytes
  lib/esp-dsp/docs/_static/esp-dsp_docs_versions.js                 371 bytes
  lib/esp-dsp/docs/en/conf.py                                       778 bytes
  lib/esp-dsp/docs/en/esp-dsp-apis.rst                             3072 bytes
  lib/esp-dsp/docs/en/esp-dsp-applications.rst                      907 bytes
  lib/esp-dsp/docs/en/esp-dsp-benchmarks.rst                      19080 bytes
  lib/esp-dsp/docs/en/esp-dsp-examples.rst                         5353 bytes
  lib/esp-dsp/docs/en/esp-dsp-library.rst                          3329 bytes
  lib/esp-dsp/docs/en/index.rst                                     798 bytes
  lib/esp-dsp/modules/common/include/dsp_common.h                  2321 bytes
  lib/esp-dsp/modules/common/include/dsp_err.h                      752 bytes
  lib/esp-dsp/modules/common/include/dsp_err_codes.h               1228 bytes
  lib/esp-dsp/modules/common/include/dsp_platform.h                1002 bytes
  lib/esp-dsp/modules/common/include/dsp_tests.h                   1410 bytes
  lib/esp-dsp/modules/common/include/dsp_types.h                    938 bytes
  lib/esp-dsp/modules/common/include/esp_dsp.h                     1471 bytes
  lib/esp-dsp/modules/common/include_sim/esp_attr.h                 756 bytes
  lib/esp-dsp/modules/common/include_sim/esp_err.h                  879 bytes
  lib/esp-dsp/modules/common/include_sim/esp_log.h                  791 bytes
  lib/esp-dsp/modules/common/include_sim/sdkconfig.h                 69 bytes
  lib/esp-dsp/modules/common/misc/aes3_tie_log.c                   5459 bytes
  lib/esp-dsp/modules/common/misc/dsps_pwroftwo.cpp                 890 bytes
  lib/esp-dsp/modules/conv/float/dspi_conv_f32_ansi.c              8165 bytes
  lib/esp-dsp/modules/conv/float/dsps_ccorr_f32_ae32.S             3715 bytes
  lib/esp-dsp/modules/conv/float/dsps_ccorr_f32_ansi.c             2366 bytes
  lib/esp-dsp/modules/conv/float/dsps_conv_f32_ae32.S              3716 bytes
  lib/esp-dsp/modules/conv/float/dsps_conv_f32_ansi.c              2306 bytes
  lib/esp-dsp/modules/conv/float/dsps_conv_f32_m_ae32.S            1309 bytes
  lib/esp-dsp/modules/conv/float/dsps_corr_f32_ae32.S              2238 bytes
  lib/esp-dsp/modules/conv/float/dsps_corr_f32_ansi.c              1314 bytes
  lib/esp-dsp/modules/conv/include/dspi_conv.h                     1558 bytes
  lib/esp-dsp/modules/conv/include/dsps_ccorr.h                    2033 bytes
  lib/esp-dsp/modules/conv/include/dsps_conv.h                     1887 bytes
  lib/esp-dsp/modules/conv/include/dsps_conv_platform.h             415 bytes
  lib/esp-dsp/modules/conv/include/dsps_corr.h                     1968 bytes
  lib/esp-dsp/modules/conv/test/test_dspi_conv_f32_ansi.c          4544 bytes
  lib/esp-dsp/modules/conv/test/test_dsps_ccorr_f32_ae32.c         2500 bytes
  lib/esp-dsp/modules/conv/test/test_dsps_ccorr_f32_ansi.c         3512 bytes
  lib/esp-dsp/modules/conv/test/test_dsps_conv_f32_ae32.c          5077 bytes
  lib/esp-dsp/modules/conv/test/test_dsps_conv_f32_ansi.c          4943 bytes
  lib/esp-dsp/modules/conv/test/test_dsps_corr_f32_ae32.c          2490 bytes
  lib/esp-dsp/modules/conv/test/test_dsps_corr_f32_ansi.c          2393 bytes
  lib/esp-dsp/modules/dct/float/dsps_dct_f32.c                     3219 bytes
  lib/esp-dsp/modules/dct/float/dsps_dctiv_f32.c                   3228 bytes
  lib/esp-dsp/modules/dct/float/dsps_dstiv_f32.c                   3167 bytes
  lib/esp-dsp/modules/dct/include/dsps_dct.h                       4593 bytes
  lib/esp-dsp/modules/dct/test/test_dsps_dct_f32.c                 5122 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_off_s16_aes3.S    16956 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_off_s16_ansi.c     1839 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_off_s16_arp4.S     2928 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_off_s8_aes3.S    17082 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_off_s8_ansi.c     1832 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_off_s8_arp4.S     2851 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_off_u16_aes3.S    17637 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_off_u16_ansi.c     1845 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_off_u16_arp4.S     2937 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_off_u8_aes3.S    17039 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_off_u8_ansi.c     1838 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_off_u8_arp4.S     2828 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_s16_aes3.S       14933 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_s16_ansi.c        1799 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_s16_arp4.S        2713 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_s8_aes3.S        14880 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_s8_ansi.c         1793 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_s8_arp4.S         2649 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_u16_aes3.S       14668 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_u16_ansi.c        1804 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_u16_arp4.S        2718 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_u8_aes3.S        14763 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_u8_ansi.c         1798 bytes
  lib/esp-dsp/modules/dotprod/fixed/dspi_dotprod_u8_arp4.S         2626 bytes
  lib/esp-dsp/modules/dotprod/fixed/dsps_dotprod_s16_ae32.S        1893 bytes
  lib/esp-dsp/modules/dotprod/fixed/dsps_dotprod_s16_ansi.c        1143 bytes
  lib/esp-dsp/modules/dotprod/fixed/dsps_dotprod_s16_arp4.S        2214 bytes
  lib/esp-dsp/modules/dotprod/fixed/dsps_dotprod_s16_m_ae32.S      3555 bytes
  lib/esp-dsp/modules/dotprod/fixed/dsps_dp_s8_aes3.S              1862 bytes
  lib/esp-dsp/modules/dotprod/fixed/dsps_dp_s8_ansi.c               274 bytes
  lib/esp-dsp/modules/dotprod/float/dspi_dotprod_f32_ansi.c        1688 bytes
  lib/esp-dsp/modules/dotprod/float/dspi_dotprod_off_f32_ansi.c     1717 bytes
  lib/esp-dsp/modules/dotprod/float/dsps_dotprod_f32_ae32.S        1732 bytes
  lib/esp-dsp/modules/dotprod/float/dsps_dotprod_f32_aes3.S        2242 bytes
  lib/esp-dsp/modules/dotprod/float/dsps_dotprod_f32_ansi.c         875 bytes
  lib/esp-dsp/modules/dotprod/float/dsps_dotprod_f32_arp4.S        1926 bytes
  lib/esp-dsp/modules/dotprod/float/dsps_dotprod_f32_m_ae32.S      1440 bytes
  lib/esp-dsp/modules/dotprod/float/dsps_dotprode_f32_ae32.S       1719 bytes
  lib/esp-dsp/modules/dotprod/float/dsps_dotprode_f32_ansi.c        914 bytes
  lib/esp-dsp/modules/dotprod/float/dsps_dotprode_f32_arp4.S       1942 bytes
  lib/esp-dsp/modules/dotprod/float/dsps_dotprode_f32_m_ae32.S     1387 bytes
  lib/esp-dsp/modules/dotprod/include/dspi_dotprod.h               9676 bytes
  lib/esp-dsp/modules/dotprod/include/dspi_dotprod_platform.h       500 bytes
  lib/esp-dsp/modules/dotprod/include/dsps_dotprod.h               6023 bytes
  lib/esp-dsp/modules/dotprod/include/dsps_dotprod_platform.h       906 bytes
  lib/esp-dsp/modules/dotprod/test/test_dotprod_f32.c              4982 bytes
  lib/esp-dsp/modules/dotprod/test/test_dotprod_s16.c              6784 bytes
  lib/esp-dsp/modules/dotprod/test/test_dotprode_f32.c             4907 bytes
  lib/esp-dsp/modules/dotprod/test/test_dspi_dotprod_f32_ansi.c     2316 bytes
  lib/esp-dsp/modules/dotprod/test/test_dspi_dotprod_off_f32_ansi.c     2396 bytes
  lib/esp-dsp/modules/dotprod/test/test_dspi_dotprod_off_s16_aes3.c     4480 bytes
  lib/esp-dsp/modules/dotprod/test/test_dspi_dotprod_off_s16_ansi.c     2452 bytes
  lib/esp-dsp/modules/dotprod/test/test_dspi_dotprod_off_s8_aes3.c     5231 bytes
  lib/esp-dsp/modules/dotprod/test/test_dspi_dotprod_off_s8_ansi.c     2448 bytes
  lib/esp-dsp/modules/dotprod/test/test_dspi_dotprod_off_u16_aes3.c     4495 bytes
  lib/esp-dsp/modules/dotprod/test/test_dspi_dotprod_off_u16_ansi.c     2485 bytes
  lib/esp-dsp/modules/dotprod/test/test_dspi_dotprod_off_u8_aes3.c     5246 bytes
  lib/esp-dsp/modules/dotprod/test/test_dspi_dotprod_off_u8_ansi.c     2461 bytes
  lib/esp-dsp/modules/dotprod/test/test_dspi_dotprod_s16_aes3.c     4332 bytes
  lib/esp-dsp/modules/dotprod/test/test_dspi_dotprod_s16_ansi.c     2371 bytes
  lib/esp-dsp/modules/dotprod/test/test_dspi_dotprod_s8_aes3.c     5051 bytes
  lib/esp-dsp/modules/dotprod/test/test_dspi_dotprod_s8_ansi.c     2327 bytes
  lib/esp-dsp/modules/dotprod/test/test_dspi_dotprod_u16_aes3.c     4348 bytes
  lib/esp-dsp/modules/dotprod/test/test_dspi_dotprod_u16_ansi.c     2383 bytes
  lib/esp-dsp/modules/dotprod/test/test_dspi_dotprod_u8_aes3.c     5068 bytes
  lib/esp-dsp/modules/dotprod/test/test_dspi_dotprod_u8_ansi.c     2339 bytes
  lib/esp-dsp/modules/dotprod/test/test_dsps_dp_s8_aexx.c          2724 bytes
  lib/esp-dsp/modules/dotprod/test/test_dsps_dp_s8_ansi.c          2483 bytes
  lib/esp-dsp/modules/fft/fixed/dsps_fft2r_sc16_ae32.S             6273 bytes
  lib/esp-dsp/modules/fft/fixed/dsps_fft2r_sc16_aes3.S             5878 bytes
  lib/esp-dsp/modules/fft/fixed/dsps_fft2r_sc16_ansi.c             9426 bytes
  lib/esp-dsp/modules/fft/fixed/dsps_fft2r_sc16_arp4.S             4483 bytes
  lib/esp-dsp/modules/fft/float/dsps_bit_rev_lookup_fc32_aes3.S     1699 bytes
  lib/esp-dsp/modules/fft/float/dsps_fft2r_bitrev_tables_fc32.c    55509 bytes
  lib/esp-dsp/modules/fft/float/dsps_fft2r_fc32_ae32.c             3893 bytes
  lib/esp-dsp/modules/fft/float/dsps_fft2r_fc32_ae32_.S            3678 bytes
  lib/esp-dsp/modules/fft/float/dsps_fft2r_fc32_aes3_.S            3655 bytes
  lib/esp-dsp/modules/fft/float/dsps_fft2r_fc32_ansi.c            10335 bytes
  lib/esp-dsp/modules/fft/float/dsps_fft2r_fc32_arp4.S             3118 bytes
  lib/esp-dsp/modules/fft/float/dsps_fft4r_bitrev_tables_fc32.c    38087 bytes
  lib/esp-dsp/modules/fft/float/dsps_fft4r_fc32_ae32.c             5978 bytes
  lib/esp-dsp/modules/fft/float/dsps_fft4r_fc32_ae32_.S            7631 bytes
  lib/esp-dsp/modules/fft/float/dsps_fft4r_fc32_aes3_.S            7652 bytes
  lib/esp-dsp/modules/fft/float/dsps_fft4r_fc32_ansi.c            10216 bytes
  lib/esp-dsp/modules/fft/float/dsps_fft4r_fc32_arp4.S             6414 bytes
  lib/esp-dsp/modules/fft/include/dsps_fft2r.h                     9572 bytes
  lib/esp-dsp/modules/fft/include/dsps_fft2r_platform.h             947 bytes
  lib/esp-dsp/modules/fft/include/dsps_fft4r.h                     7462 bytes
  lib/esp-dsp/modules/fft/include/dsps_fft4r_platform.h            1191 bytes
  lib/esp-dsp/modules/fft/include/dsps_fft_tables.h                2909 bytes
  lib/esp-dsp/modules/fft/test/test_dsps_fft2r_fc32_ae32.c         4875 bytes
  lib/esp-dsp/modules/fft/test/test_dsps_fft2r_fc32_ansi.c         3849 bytes
  lib/esp-dsp/modules/fft/test/test_dsps_fft2r_sc16_ae32.c         6604 bytes
  lib/esp-dsp/modules/fft/test/test_dsps_fft2r_sc16_ansi.c         4270 bytes
  lib/esp-dsp/modules/fft/test/test_dsps_fft4r_fc32_ae32.c         5779 bytes
  lib/esp-dsp/modules/fft/test/test_dsps_fft4r_fc32_ansi.c         6848 bytes
  lib/esp-dsp/modules/fft/test_sim/Makefile                        1771 bytes
  lib/esp-dsp/modules/fft/test_sim/main.c                           218 bytes
  lib/esp-dsp/modules/fft/test_sim/test_fft2r.c                    1931 bytes
  lib/esp-dsp/modules/fir/fixed/dsps_fir_s16_m_ae32.S              3489 bytes
  lib/esp-dsp/modules/fir/fixed/dsps_fird_init_s16.c               5299 bytes
  lib/esp-dsp/modules/fir/fixed/dsps_fird_s16_ae32.S               6600 bytes
  lib/esp-dsp/modules/fir/fixed/dsps_fird_s16_aes3.S              72710 bytes
  lib/esp-dsp/modules/fir/fixed/dsps_fird_s16_ansi.c               1604 bytes
  lib/esp-dsp/modules/fir/fixed/dsps_fird_s16_arp4.S               4673 bytes
  lib/esp-dsp/modules/fir/fixed/dsps_firmr_init_s16.c              1854 bytes
  lib/esp-dsp/modules/fir/fixed/dsps_firmr_s16_ansi.c              1640 bytes
  lib/esp-dsp/modules/fir/float/dsps_fir_f32_ae32.S                2795 bytes
  lib/esp-dsp/modules/fir/float/dsps_fir_f32_aes3.S                7701 bytes
  lib/esp-dsp/modules/fir/float/dsps_fir_f32_ansi.c                1242 bytes
  lib/esp-dsp/modules/fir/float/dsps_fir_init_f32.c                1963 bytes
  lib/esp-dsp/modules/fir/float/dsps_fird_f32_ae32.S               2931 bytes
  lib/esp-dsp/modules/fir/float/dsps_fird_f32_aes3.S               8708 bytes
  lib/esp-dsp/modules/fir/float/dsps_fird_f32_ansi.c               1320 bytes
  lib/esp-dsp/modules/fir/float/dsps_fird_f32_arp4.S               2983 bytes
  lib/esp-dsp/modules/fir/float/dsps_fird_init_f32.c               1469 bytes
  lib/esp-dsp/modules/fir/float/dsps_firmr_f32_ansi.c              1102 bytes
  lib/esp-dsp/modules/fir/float/dsps_firmr_init_f32.c              1557 bytes
  lib/esp-dsp/modules/fir/include/dsps_fir.h                      14480 bytes
  lib/esp-dsp/modules/fir/include/dsps_fir_platform.h              1033 bytes
  lib/esp-dsp/modules/fir/include/dsps_resampler.h                 5099 bytes
  lib/esp-dsp/modules/fir/resampler/dsps_resampler_mr.c            2784 bytes
  lib/esp-dsp/modules/fir/resampler/dsps_resampler_ph.c            2057 bytes
  lib/esp-dsp/modules/fir/test/test_dsps_fir_f32_ae32.c            3697 bytes
  lib/esp-dsp/modules/fir/test/test_dsps_fir_f32_ansi.c            3312 bytes
  lib/esp-dsp/modules/fir/test/test_dsps_fird_f32_ae32.c           3485 bytes
  lib/esp-dsp/modules/fir/test/test_dsps_fird_f32_ansi.c           2878 bytes
  lib/esp-dsp/modules/fir/test/test_dsps_fird_s16_ae32.c          13508 bytes
  lib/esp-dsp/modules/fir/test/test_dsps_fird_s16_ansi.c           9383 bytes
  lib/esp-dsp/modules/fir/test/test_dsps_firmr_f32_ansi.c          2631 bytes
  lib/esp-dsp/modules/fir/test/test_dsps_firmr_s16_ansi.c          9230 bytes
  lib/esp-dsp/modules/fir/test/test_dsps_resampler_mr_f32.c        2253 bytes
  lib/esp-dsp/modules/fir/test/test_dsps_resampler_ph_f32.c        3325 bytes
  lib/esp-dsp/modules/fir/test_sim/Makefile                        1577 bytes
  lib/esp-dsp/modules/fir/test_sim/main.c                           175 bytes
  lib/esp-dsp/modules/fir/test_sim/test_fir.c                       993 bytes
  lib/esp-dsp/modules/iir/biquad/dsps_biquad_f32_ae32.S            2309 bytes
  lib/esp-dsp/modules/iir/biquad/dsps_biquad_f32_aes3.S            2417 bytes
  lib/esp-dsp/modules/iir/biquad/dsps_biquad_f32_ansi.c             984 bytes
  lib/esp-dsp/modules/iir/biquad/dsps_biquad_f32_arp4.S            2625 bytes
  lib/esp-dsp/modules/iir/biquad/dsps_biquad_gen_f32.c             7000 bytes
  lib/esp-dsp/modules/iir/biquad/dsps_biquad_sf32_ae32.S           2814 bytes
  lib/esp-dsp/modules/iir/biquad/dsps_biquad_sf32_ansi.c           1184 bytes
  lib/esp-dsp/modules/iir/biquad/dsps_biquad_sf32_arp4.S           3677 bytes
  lib/esp-dsp/modules/iir/include/dsps_biquad.h                    3660 bytes
  lib/esp-dsp/modules/iir/include/dsps_biquad_gen.h                7349 bytes
  lib/esp-dsp/modules/iir/include/dsps_biquad_platform.h            724 bytes
  lib/esp-dsp/modules/iir/test/test_bq_f32_ae32.c                  3210 bytes
  lib/esp-dsp/modules/iir/test/test_bq_f32_ansi.c                  2134 bytes
  lib/esp-dsp/modules/iir/test/test_bq_sf32_ae32.c                 3269 bytes
  lib/esp-dsp/modules/iir/test/test_bq_sf32_ansi.c                 3192 bytes
  lib/esp-dsp/modules/iir/test_sim/Makefile                        1560 bytes
  lib/esp-dsp/modules/iir/test_sim/main.c                           189 bytes
  lib/esp-dsp/modules/iir/test_sim/test_iir_biquad.c               1462 bytes
  lib/esp-dsp/modules/kalman/ekf/CMakeLists.txt                     104 bytes
  lib/esp-dsp/modules/kalman/ekf/common/ekf.cpp                   12147 bytes
  lib/esp-dsp/modules/kalman/ekf/include/ekf.h                     6792 bytes
  lib/esp-dsp/modules/kalman/ekf_imu13states/ekf_imu13states.cpp     9241 bytes
  lib/esp-dsp/modules/kalman/ekf_imu13states/docs/README.md        2649 bytes
  lib/esp-dsp/modules/kalman/ekf_imu13states/include/ekf_imu13states.h     3810 bytes
  lib/esp-dsp/modules/kalman/ekf_imu13states/test/test_ekf_imu13states.cpp     2643 bytes
  lib/esp-dsp/modules/math/add/fixed/dsps_add_s16_ae32.S           2494 bytes
  lib/esp-dsp/modules/math/add/fixed/dsps_add_s16_aes3.S           3232 bytes
  lib/esp-dsp/modules/math/add/fixed/dsps_add_s16_ansi.c            717 bytes
  lib/esp-dsp/modules/math/add/fixed/dsps_add_s8_aes3.S            2962 bytes
  lib/esp-dsp/modules/math/add/fixed/dsps_add_s8_ansi.c             707 bytes
  ... (217 additional files omitted from tree)
```

## Source & Config Snapshot (15/320 files, mode=sliced)
### `platformio.ini` (3999 bytes, 145 lines)
```ini
    1: [platformio]
    2: default_envs = lilygo-t-display-s3
    3: 
    4: [env:bpi-leaf-s3]
    5: platform = https://github.com/pioarduino/platform-espressif32/releases/download/61.04.00/platform-espressif32.zip
    6: board = esp32-s3-devkitc-1
    7: framework = arduino
    8: lib_ldf_mode = deep+
    9: monitor_speed = 115200
   10: monitor_dtr = 0
   11: monitor_rts = 0
   12: 
   13: board_upload.flash_size = 8MB
   14: board_build.partitions = partitions.csv
   15: board_build.filesystem = fatfs
   16: board_build.f_cpu = 240000000L
   17: board_build.f_flash = 80000000L
   18: board_build.psram_freq = 80m
   19: board_build.psram_type = qspi
   20: board_build.flash_mode = qio
   21: board_build.arduino.memory_type = qio_qspi
   22: 
   23: lib_deps = 
   24:     FS
   25:     https://github.com/tttapa/Control-Surface.git#2.1.2
   26:     h2zero/NimBLE-Arduino
   27: 
   28: build_flags = 
   29:     -D TARGET_BANANA
   30:     -D CS_USE_FREERTOS_THREAD=1
   31:     -D FW_MODE_HYBRID=1
   32:     -DBOARD_HAS_PSRAM
   33:     -D ARDUINO_USB_MODE=0
   34:     -D ARDUINO_USB_CDC_ON_BOOT=1
   35:     -D CORE_DEBUG_LEVEL=0
   36:     -D USB_MANUFACTURER="\"BananaPi\""
   37:     -D USB_PRODUCT="\"MultiFX_Controller\""
   38:     -D CONFIG_BT_NIMBLE_MAX_CONNECTIONS=3
   39:     -ffast-math
   40:     -ftree-vectorize
   41:     -fsingle-precision-constant
   42:     -I"${platformio.packages_dir}/framework-arduinoespressif32/libraries/FS/src"
   43:     -I lib/esp-dsp/modules/fft/include
   44:     -I lib/esp-dsp/modules/common/include
   45:     -I lib/esp-dsp/modules/math/include
   46:     -I lib/esp-dsp/modules/wind/include
   47:     -I lib/esp-dsp/modules/iir/include
   48:     -I src/core
   49:     -I src/dsp
   50:     -I src/dsp/effects
   51:     -I src/hardware
   52:     -I src/control
   53:     -I src/system
   54: 
   55: [env:lilygo-t-display-s3]
   56: platform = https://github.com/pioarduino/platform-espressif32/releases/download/61.04.00/platform-espressif32.zip
   57: board = lilygo-t-display-s3
   58: framework = arduino
   59: lib_ldf_mode = deep+
   60: monitor_speed = 115200
   61: monitor_dtr = 0
   62: monitor_rts = 0
   63: 
   64: board_upload.flash_size = 16MB
   65: board_build.partitions = partitions_16MB.csv
   66: board_build.filesystem = fatfs
   67: board_build.f_cpu = 240000000L
   68: board_build.f_flash = 80000000L
   69: board_build.psram_freq = 80m
   70: board_build.psram_type = opi
   71: board_build.flash_mode = qio
   72: board_build.arduino.memory_type = qio_opi
   73: 
   74: lib_deps = 
   75:     FS
   76:     https://github.com/tttapa/Control-Surface.git#2.1.2
   77:     bodmer/TFT_eSPI@^2.5.43
   78:     h2zero/NimBLE-Arduino
   79: 
   80: build_unflags =
   81: 
   82: build_flags = 
   83:     -D TARGET_LILYGO
   84:     -D FW_MODE_HYBRID=1
   85:     -D ARDUINO_LOOP_STACK_SIZE=16384
   86:     -D CS_USE_FREERTOS_THREAD=1
   87:     -ffast-math
   88:     -fno-finite-math-only
   89:     -ftree-vectorize
   90:     -DBOARD_HAS_PSRAM
   91:     -D ARDUINO_USB_MODE=0 
   92:     -D ARDUINO_USB_CDC_ON_BOOT=1 
   93:     -D CONFIG_SPIRAM_SPEED_80M=1
   94:     -D CONFIG_SPIRAM_MODE_OCT=1
   95:     -D CONFIG_FREERTOS_HZ=1000    
   96:     -D CORE_DEBUG_LEVEL=0    
   97:     -D CONFIG_NIMBLE_CPP_LOG_LEVEL=0
   98:     -D CONFIG_BT_NIMBLE_PINNED_TO_CORE=1
   99:     -D CONFIG_BT_CTRL_PINNED_TO_CORE=1
  100:     -D CONFIG_BT_NIMBLE_TASK_STACK_SIZE=5120
  101:     -D CONFIG_BT_NIMBLE_MAX_CONNECTIONS=3
  102:     -D USB_MANUFACTURER="\"TTGO\""
  103:     -D USB_PRODUCT="\"TTGO\""
  104:     -D CONFIG_ESP32S3_DATA_CACHE_LINE_64B=y
  105:     -D CONFIG_ESP32S3_INSTRUCTION_CACHE_LINE_64B=y
  106:     -D CONFIG_ESP32S3_INSTRUCTION_CACHE_SIZE_32KB=y
  107:     -I"${platformio.packages_dir}/framework-arduinoespressif32/libraries/FS/src"
  108:     -I lib/esp-dsp/modules/fft/include
  109:     -I lib/esp-dsp/modules/common/include
  110:     -I lib/esp-dsp/modules/math/include
  111:     -I lib/esp-dsp/modules/wind/include
  112:     -I lib/esp-dsp/modules/iir/include
  113:     -fsingle-precision-constant
  114:     -D USER_SETUP_LOADED=1
  115:     -include include/tft_setup.h
  116:     -I src/core
  117:     -I src/dsp
  118:     -I src/dsp/effects
  119:     -I src/hardware
  120:     -I src/control
  121:     -I src/system
  122: extra_scripts = pre:scripts/pio_version.py
  123: 
  124: [env:lilygo-stress-test]
  125: extends = env:lilygo-t-display-s3
  126: build_flags =
  127:     ${env:lilygo-t-display-s3.build_flags}
  128:     -D ENABLE_STRESS_TESTER=1
  129:     -D ENABLE_ADVANCED_TELEMETRY=1
  130: 
  131: [env:native]
  132: platform = native
  133: test_framework = custom
  134: test_filter = test_native
  135: build_flags =
  136:     -std=c++17
  137:     -O2
  138:     -Wall
  139:     -Wextra
  140:     -I include
  141:     -I src/core
  142:     -I src/dsp
  143:     -I src/control
  144:     -I src/hardware
  145: extra_scripts = pre:scripts/pio_version.py
```

### `README.md` (4922 bytes, 51 lines)
```markdown
    1: # MultiFX — ESP32-S3 Real-Time Guitar Multi-Effects Processor
    2: 
    3: Low-latency dual-core **ESP32-S3R8** guitar pitch-shifter and multi-effects firmware built on **PlatformIO** (`Arduino-ESP32 v4.0.0` / **ESP-IDF v6.1.1**) for the **LilyGO T-Display-S3** mounted on the 4-layer **`audiofx`** mixed-signal carrier PCB.
    4: 
    5: ---
    6: 
    7: ## Hardware & Real-Time Architecture (`[env:lilygo-t-display-s3]`)
    8: - **MCU & Memory:** `ESP32-S3R8` @ 240 MHz (dual-core Xtensa LX7, 16 MB QIO Flash `partitions_16MB.csv`, 8 MB Octal PSRAM @ 80 MHz, 64-byte data/instruction cache lines).
    9: - **Audio I/O (`Mode 0 I2S`, 32-bit Stereo Slots @ 48 kHz / 96 kHz):**
   10:   - **Input:** Guitar TRS (`J12`) -> self-biased `J201` JFET buffer -> **TI `PCM1808`** 24-bit I2S ADC (`MCLK=GPIO 43` 384x, `BCLK=GPIO 44`, `WS=GPIO 18`, `DIN=GPIO 17`).
   11:   - **Output:** **TI `PCM5102A`** (`GY-PCM5102`, `DOUT=GPIO 21`, internal BCK PLL) -> `SP3T` routing switch -> TRS output (`J11`).
   12: - **Dual-Core FreeRTOS Partitioning:**
   13:   - **Core 0 (`AudioDSPTask` Priority 20 `IRAM_ATTR`, plus NimBLE Host & Controller via `sdkconfig.h`):** Dedicated lock-free real-time I2S DMA + DSP engine (`Whammy`, `MonoPolyTracker`, `Freeze`, `Feedback`, `Harmony`, `Capo`, `Synth`, `Pad`, `Chorus`, `Swell`, `Vibrato`), alongside dual-role BLE MIDI (`M-VAVE` / `NUX` / Host; precompiled `sdkconfig.h` overrides `platformio.ini` to pin NimBLE to Core 0).
   14:   - **Core 1 (`loopTask`, `LUTUpdateTask`, `USB_MSC_Task`, TinyUSB):** 8-bit parallel `ST7789` 320x170 TFT UI (`TFT_eSPI`), expression pedal/knob ADC polling (`PB1..PB3`, `PAR1`), async 16384-point PSRAM pitch LUT generation, BLE state machine/UI handling, USB MIDI, and TinyUSB FATFS Mass Storage (`ffat`) + OTA updates.
   15: 
   16: ---
   17: 
   18: ## Build & Flash (PlatformIO)
   19: 
   20: ```bash
   21: # Build active LilyGO T-Display-S3 target
   22: pio run -e lilygo-t-display-s3
   23: 
   24: # Upload firmware over USB-C
   25: pio run -e lilygo-t-display-s3 -t upload
   26: ```
   27: 
   28: **Target Note:** `[env:lilygo-t-display-s3]` (`-D TARGET_LILYGO`) is the active production target. `[env:bpi-leaf-s3]` (`TARGET_BANANA` / `src/hardware/BananaHardware.h`) is a legacy board configuration and is excluded from live-rig firmware audits.
   29: 
   30: ---
   31: 
   32: ## Repository Documentation & AI Audit Guides
   33: 
   34: | File | Purpose |
   35: | :--- | :--- |
   36: | **`GEMINI.md`** | Primary entrypoint for **Gemini** and online chat AI audits: mandatory reading order, hard exclusions, 40-file Stage 1–4 manifest, and citation rules. |
   37: | **`AUDIT_RULES.md`** | Canonical live-rig QA rules, `P0-Crash` / `P1-Freeze` / `P2-Risk` definitions, False-Positive Registry (`FP-01` through `FP-08`), §6 Task/Priority/Lock Matrix, and §8 Mode A -> Mode B handoff contract. |
   38: | **`HARDWARE_REF.md`** | Verified `LilyGO T-Display-S3` schematic reference (`GPIO 15` `PWR_EN` vs. `GPIO 38` `TFT_BL`, pin map, 16 MB flash partitions, 64B/16B/8B alignment tiers). |
   39: | **`notes/HW setup multiFX.md`** | Passive KiCad hardware specification for the 4-layer `olekopyto/audiofx` carrier PCB (`PSU`, `J201` + `PCM1808`, `PCM5102A`, `PB1..PB3`, `PK1..PK5`). |
   40: | **`AGENTS.md`** | Universal root entrypoint for CLI/IDE coding and local LLM audit agents (links all tools to `AUDIT_RULES.md` and `HARDWARE_REF.md`). |
   41: | **`CLAUDE.md`** | Project entrypoint for Claude Code CLI (`@`-imports `AGENTS.md`, `GEMINI.md`, `AUDIT_RULES.md`, `HARDWARE_REF.md`, and `notes/HW setup multiFX.md`). |
   42: 
   43: ---
   44: 
   45: ## Firmware Version & Automation Layers
   46: - **Firmware Release Stamp (`VERSION.txt`):** Canonical SemVer string (`1.0.6`, injected as `-D FW_VERSION` at build time via `scripts/pio_version.py` and auto-bumped on commit via `.githooks/pre-commit` + `scripts/bump_version.py`).
   47: - **Layer 1 — Build, Logged USB-Serial Upload & USB-MSC OTA Deploy (`scripts/upload_fw.sh`, `scripts/deploy_ota.sh`, `.vscode/tasks.json`):** Uploads via USB-Serial (`logs/upload/latest.log`, optional `--monitor` -> `logs/monitor/latest.log`) or stages `firmware.bin <= 4 MB` onto the `ffat` USB MSC drive (`logs/deploy_ota/latest.log`), preserving `nvs`.
   48: - **Layer 2 — Zero-Hardware Build & Static Gate (`scripts/verify_build.sh`):** Verifies `VERSION.txt` sync, Python/Bash syntax, `pio run -e lilygo-t-display-s3`, `compile_commands.json`, and `cppcheck` on `src/`.
   49: - **Layer 3 — Host-Native DSP & MIDI Unit Tests (`pio test -e native`, `test/test_native/test_main.cpp`):** Runs pitch LUT, battery curve, MIDI CC routing, ring-buffer wrap, and `NaN`/`Inf` safety checks natively on macOS.
   50: - **Layer 4 — HIL USB-MIDI Soak & Core-Dump Decoder (`scripts/hil_soak_test.py`, `scripts/decode_coredump.sh`, `[env:lilygo-stress-test]`):** Drives automated USB-MIDI sweeps while asserting zero `audioUnderflows`/`phaseTears`/`>160k` DSP cycles and decodes `0xFF0000` panic core dumps.
   51: - **Layer 5 — KiCad-to-Firmware Pin Verifier (`scripts/verify_kicad_pinmap.py`):** Cross-checks `olekopyto/audiofx` PCB nets and `HARDWARE_REF.md` against `BoardHAL.h`, `PowerManager.h`, and `include/tft_setup.h`.
```

### `AGENTS.md` (2725 bytes, 22 lines)
```markdown
    1: # AGENTS.md — MultiFX ESP32-S3 Universal AI Agent & Audit Entrypoint
    2: 
    3: Single-source-of-truth project entrypoint for coding and audit agents (**Claude Code**, **Codex**, **Cursor**, **Aider**, **Gemini**, and local LLM runners such as `qwen3.5-9b-mlx`).
    4: 
    5: ## 1. Mandatory Ground-Truth References (Read Before Acting)
    6: Do **not** duplicate or override hardware/concurrency rules elsewhere—always enforce these canonical files directly:
    7: 1. **`AUDIT_RULES.md`** — Read-only QA constraints, `P0-Crash` / `P1-Freeze` / `P2-Risk` severities, False-Positive Registry (`FP-01` through `FP-08`), §6 Core/Task/Priority/Lock Matrix, §7 active vs. excluded file scope, and §8 Mode A -> Mode B disproof-first contract.
    8: 2. **`HARDWARE_REF.md`** — Verified LilyGO T-Display-S3 (`ESP32-S3R8`) pin map, `GPIO 15` (`PWR_EN`) vs. `GPIO 38` (`TFT_BL`) power/backlight circuit, Mode 0 I2S routing, 16 MB flash partitions, and 64B/16B/8B alignment tiers.
    9: 3. **`notes/HW setup multiFX.md`** — 4-layer `olekopyto/audiofx` carrier PCB analog front-end (`+5VA` rail, `J201` buffer, `PCM1808` ADC, `GY-PCM5102` DAC, `ADC1` vs. `ADC2` controls).
   10: 4. **`GEMINI.md`** — 40-file Stage 1–5 audit map and stopping-gate protocol for online multi-stage chat audits.
   11: 
   12: ## 2. Active Target & Hard Boundaries
   13: - **Target Hardware ONLY:** `[env:lilygo-t-display-s3]` (`-D TARGET_LILYGO`, `ESP32-S3R8`, `ENABLE_SERIAL_DEBUG == 0`).
   14: - **Core Pinning Note (`FP-08`):** Precompiled Arduino-ESP32 `sdkconfig.h` pins **NimBLE Host & Controller to Core 0** alongside `AudioDSPTask` (Priority 20, `IRAM_ATTR`), overriding the `CONFIG_BT_*_PINNED_TO_CORE=1` build flags in `platformio.ini`. `loopTask`, `LUTUpdateTask`, `USB_MSC_Task`, and TinyUSB run on **Core 1**.
   15: - **Out-of-Scope Files & States:** Ignore `lib/esp-dsp/**`, `src/hardware/BananaHardware.h`, `partitions.csv`, `TARGET_BANANA`, disabled `src/system/StressTester.h`, Knob/Editor mode (`isKnobEditMode`), Saving screens (`showSavingScreen`, `manualSaveRequested`), `#if 0` / `#if ENABLE_SERIAL_DEBUG` blocks, and non-firmware repo files listed in `AUDIT_RULES.md` §7.
   16: 
   17: ## 3. Build, Test & Citation Rules
   18: - **Verify Changes:** `./scripts/verify_build.sh --quick --no-log` (docs/scripts/pinmap/native tests) or `./scripts/verify_build.sh` (full PlatformIO `lilygo-t-display-s3` build + `cppcheck`).
   19: - **Version Sync:** Never manually break the `VERSION.txt` <-> `README.md` SemVer stamp (`scripts/bump_version.py --verify-sync`).
   20: - **Audit Citations:**
   21:   - Unnumbered repo reads (chat / IDE / CLI): cite exact **relative file path + class/function symbol + verbatim 3–8 line code quote**.
   22:   - Numbered AST slices (`L0001:` local runners): cite exact **`file:Lstart-Lend` + verbatim code quote**.
```

### `AUDIT_RULES.md` (17230 bytes, 89 lines)
```markdown
    1: # MultiFX ESP32-S3 Firmware Audit Rules (Canonical Source of Truth)
    2: 
    3: This file defines the canonical live-rig QA audit rules for the `MultiFX` firmware repository and pairs with **`HARDWARE_REF.md`**, **`GEMINI.md`**, and **`notes/HW setup multiFX.md`** (verified against `T_Display_S3.pdf`, `olekopyto/audiofx`, and `platformio.ini`).
    4: These rules govern both:
    5: 1. **Online Multi-Stage Chat Audits (Gemini / Claude / ChatGPT):** Sequential Stage 1 -> Stage 5 repository reviews over uploaded project archives (see `GEMINI.md` for the 40-file active manifest).
    6: 2. **Automated & CLI Local Audits:** Local AST-sliced `run-chain` / `run_stage.py` and CLI agent workflows.
    7: 
    8: ---
    9: 
   10: ## 1. Hard Scope & Mode Constraints
   11: 1. **READ-ONLY AUDIT:** Do NOT edit, write, create, or delete any repository files during an audit pass. Report findings and minimal fixes in output text only.
   12: 2. **TARGET HARDWARE ONLY:** Audit ONLY code compiled and executed for the **LilyGO T-Display-S3 (`ESP32-S3R8`, `-D TARGET_LILYGO`, `[env:lilygo-t-display-s3]`)**. Explicitly ignore `[env:bpi-leaf-s3]`, `TARGET_BANANA`, `src/hardware/BananaHardware.h`, and third-party `lib/esp-dsp/` internals.
   13: 3. **LIVE-RIG PRIORITY:** Focus strictly on real bugs that can crash, freeze, watchdog-reset, break hardware power/backlight/audio behavior, or corrupt audio/memory while playing live on stage. Do not report code style issues, minor parameter zipper noise, or speculative risks without a concrete trigger path.
   14: 4. **NON-LIVE UI & EDITOR EXCLUSIONS:** Completely ignore **Knob / Editor mode** (`isKnobEditMode`, `showKnobModeScreen`, `ESP.restart()` toggle), **Saving screens** (`showSavingScreen`, `manualSaveRequested` NVS save UI flow), cosmetic UI quirks, compile-time disabled `src/system/StressTester.h`, and inactive `#if 0` / `#if ENABLE_SERIAL_DEBUG` blocks (`ENABLE_SERIAL_DEBUG == 0` in `BoardHAL.h`).
   15: 
   16: ---
   17: 
   18: ## 2. Zero-Hallucination & Proof Standard
   19: 1. **Direct Verification Only:** Never cite a file path, symbol name, line number, FreeRTOS handle, or GPIO pin from memory. Every claim must come directly from source files inspected in the active session and `HARDWARE_REF.md`.
   20: 2. **Symbol + Verbatim Quote Citations (Online Chat) vs. Numbered Slices:**
   21:    - **Unnumbered repository files (Gemini / online chat uploads / CLI reads):** Cite the exact **relative file path + class/function symbol name + verbatim 3–8 line code quote** instead of guessing line numbers.
   22:    - **`L0001:`-prefixed source slices (automated local runners):** Cite exact `file:Lstart-Lend` ranges plus a verbatim code quote.
   23: 3. **Full Context Proof:** Before reporting a bug, verify the execution context (core pinning, task priority, ISR/critical-section/cache state, locks held, caller/callee) and schematic behavior in `HARDWARE_REF.md` to confirm the path is reachable in `TARGET_LILYGO`.
   24: 4. **No Guessing:** If a cross-file caller/callee is not visible in the current stage and cannot be verified, mark it `UNVERIFIED — NEEDS CROSS-FILE CHECK` rather than claiming a confirmed crash.
   25: 
   26: ---
   27: 
   28: ## 3. Target ESP32-S3 Live-Rig Failure Modes
   29: - **Memory & Cache Panics:** `LoadProhibited`, `StoreProhibited`, `LoadStoreAlignment` (e.g., unaligned `esp-dsp` SIMD buffers), stack/heap out-of-bounds reads/writes, unchecked `ps_malloc`/`malloc`/`heap_caps_malloc` `nullptr`, live-loop heap fragmentation, or `Cache disabled but cached memory region accessed` (flash/NVS/FATFS writes while ISRs or Core 0 DSP touch flash).
   30: - **Concurrency & Watchdogs:** Cross-core TOCTOU / UAF / non-atomic pointer or multi-field struct swaps, spinlocks held across blocking/SPI/I2S/flash calls, `Interrupt wdt`, `Task wdt` (`IDLE0`/`IDLE1` starvation), or unbounded DSP park/wait deadlocks.
   31: - **Hardware, Power Rails & Peripherals (Cross-Check `HARDWARE_REF.md`):** Reserved ESP32-S3R8 Flash/Octal-PSRAM `GPIO 26–37` collisions; power-rail / backlight control mismatches between `GPIO 15` (`PWR_EN`, diode-ORed with USB `VBUS` into `Q1` -> `Q2`/`Q3`) and `GPIO 38` (`ESP_LCD_BLK` -> `AW9364DNR` `EN`); reading `BAT_ADC` (`GPIO 4`) while `GPIO 15` is `LOW` on battery; runtime `Serial0` UART0 re-activation colliding with active I2S `MCLK`/`BCLK` (`GPIO 43`/`44`); I2S DMA error/resume deadlocks; and NimBLE / TinyUSB / `TFT_eSPI` bus or callback races.
   32: 
   33: ---
   34: 
   35: ## 4. Severity Classification
   36: Sort all confirmed findings strictly by severity:
   37: - **`P0-Crash`** — Deterministic or triggerable panic/abort (`Guru Meditation Error`, OOB write, `nullptr` dereference, alignment fault, cache-disabled flash access, heap corruption).
   38: - **`P1-Freeze`** — Deadlock, infinite spin, `Task wdt` / `Interrupt wdt` reset, permanent DSP mute/park hang, or failed wake/I2S/display resume.
   39: - **`P2-Risk`** — Real race condition, schematic/power-rail control bug (e.g., broken USB backlight blanking or uninitialized panel after `V3V` rail cut), audio/state corruption, or edge-case resource leak with a concrete live-rig trigger path.
   40: 
   41: ---
   42: 
   43: ## 5. Known Safe-Behavior & False-Positive Registry (FP-01 through FP-08)
   44: 
   45: Do **NOT** flag any intentional behavior below as a bug unless you prove the specific failure mode in the right-hand column:
   46: 
   47: | ID | Subsystem | Intended Safe Behavior (DO NOT FLAG) | ONLY Flag If You Prove This Specific Failure Mode |
   48: | :--- | :--- | :--- | :--- |
   49: | **FP-01** | Power / Standby / Screen-Off | **2-Minute Inactivity Standby Timer:** Triggering `goToLightSleep()` / `turnScreenOff()` (blanking display, parking DSP/LUT tasks, tearing down I2S, pausing ADC) after `LIGHT_SLEEP_TIMEOUT` (`120000 ms` / 120 s) of inactivity is **intentional**. | Calling sleep/standby from an ISR or while holding a shared SPI/I2C mutex; toggling `GPIO 15` (`PWR_EN`) instead of `GPIO 38` (`ESP_LCD_BLK`) so the backlight stays ON under USB `VBUS` or `V3V` cuts LCD power on battery without proper ST7789/`GPIO 38` wake restore (see `HARDWARE_REF.md` §2); failing to re-enable I2S DMA on wake; or timer overflow/wrap while playing. |
   50: | **FP-02** | Dual-Board Macros & Non-Touch Pin Map | **Banana Pi Conditionals & Mode 0 Non-Touch I2S Pin Map:** Unused `#ifdef TARGET_BANANA` / `BananaHardware.h` code, AND Mode 0 I2S routing on non-touch T-Display-S3 (`GPIO 43=MCLK`, `44=BCLK` after `Serial0.end()`, `18=WS`, `17=DIN`, `21=DOUT`; see `HARDWARE_REF.md` §3) are **intentional**. | A leaked Banana Pi GPIO compiled into `TARGET_LILYGO`; any use of reserved Flash/Octal-PSRAM `GPIO 26–37`; runtime code re-enabling `Serial0` UART0 on `GPIO 43/44` while Mode 0 I2S is active; or enabling a touch driver on `GPIO 16/17/18/21` alongside I2S. |
   51: | **FP-03** | Real-Time Audio Loop & Core Pinning | **Core 0 Priority-20 Blocking Audio Task + Intentional DSP Parking:** `AudioDSPTask` is intentionally pinned to **Core 0 at Priority 20** (`SystemBootloader.h` `run()`) blocking on `i2s_channel_read`/`i2s_channel_write` (`50 ms` timeouts) and yielding (`vTaskDelay`) on error/idle branches, while `LUTUpdateTask`, `USB_MSC_Task`, and Arduino `loop()` run on **Core 1** (note: `sdkconfig.h` redefines `CONFIG_BT_*_PINNED_TO_CORE` to `0` on Core 0). Intentional DSP parking via `tryParkAudioTasks(500)` / `unparkAudioTasks(500)` (`dsp_is_paused`/`dsp_ack_parked`) during flash writes, sample-rate swaps, or `recoverDeadI2S()` is safe. | An error, mute, or startup branch inside `AudioDSPTask` skips blocking/delay calls and spins at 100% CPU starving `IDLE0` (`TWDT`, since TWDT watches both Core 0 and Core 1); parking fails to abort cleanly on timeout; or resume skips required I2S/state reset. |
   52: | **FP-04** | Lockless Scalar Parameters | **Single-Writer / Single-Reader Aligned 32-bit Scalars:** Independent `volatile` or `std::atomic` 32-bit scalars written on Core 1 and read per block on Core 0 on 32-bit Xtensa LX7 are acceptable lock-free audio practice (minor zipper noise is not a crash). | Non-atomic multi-field struct updates, unsynchronized pointer/buffer swaps across cores without acquire/release or park synchronization, or array indices modified by UI/ISR/MIDI and used unvalidated as buffer offsets on Core 0 (`LoadProhibited` / OOB write). |
   53: | **FP-05** | Boot PSRAM, Knob/Editor Mode, Saving Screens & `#if 0` | **Boot Allocations & Non-Live Editor/Save Flows:** Dynamic `malloc`/`ps_malloc`/`heap_caps_malloc` once during boot (`setup()`/`init()`), **Knob/Editor Mode** (`isKnobEditMode`, `showKnobModeScreen`, `ESP.restart()` in `InputManager.h`), **Saving Screens** (`showSavingScreen` and the parked `manualSaveRequested` NVS save sequence in `main.cpp` / `InputManager.h` / `DisplayManager.h`), disabled `StressTester.h`, and `#if 0` inside `processPedals()` are **intentional / out of live scope**. | Unchecked `nullptr` return from `ps_malloc`/`malloc`/`heap_caps_malloc` dereferenced later in live paths; or repeated heap allocation/deallocation (`new`, `delete`, `String` growth, `std::vector::push_back`) inside live audio loops, ISRs, or rapid MIDI CC handlers. |
   54: | **FP-06** | Vendored `lib/esp-dsp` & Alignment Tiers | **Espressif `lib/esp-dsp` Internals & Tiered Alignment:** Assembly (`aes3`/`ae32`), pointer casts, and loop unrolling inside `lib/esp-dsp/` are out of scope. Firmware intentionally uses **64-byte** alignment (`heap_caps_aligned_alloc(64, ...)`) for PSRAM/DMA/DSP buffers, **16-byte** alignment for static FreeRTOS task stacks/TCBs (`SystemBootloader.h`), and **>=8-byte** alignment for `aes3` SIMD inputs. | Firmware in `src/` passing `nullptr`, under-aligned buffers (`<16B` for task stacks/TCBs, `<8B` for `dsps_fft2r_fc32_aes3_`, `<4B` for `dsps_biquad_f32_aes3`, or unaligned DMA/PSRAM buffers), or mismatched element counts into `dsps_*` / `dspi_*` (`LoadStoreAlignment` / OOB panic). |
   55: | **FP-07** | Fast-Math & NaN Guards | **`-ffast-math` Paired With `-fno-finite-math-only`:** `[env:lilygo-t-display-s3]` intentionally passes `-ffast-math` together with `-fno-finite-math-only` (and `-fsingle-precision-constant`), preserving `std::isfinite()` / `isnan()` checks in DSP code. | Removing `-fno-finite-math-only`, or introducing an unguarded division by zero / `NaN` / `Inf` feedback loop in DSP code that bypasses `isfinite()` clamping and latches audio output to silence or full-scale DC. |
   56: | **FP-08** | NimBLE Core-Pinning Override | **`sdkconfig.h` Core 0 Override vs. `platformio.ini` Flags:** `platformio.ini` retains `-D CONFIG_BT_NIMBLE_PINNED_TO_CORE=1` and `-D CONFIG_BT_CTRL_PINNED_TO_CORE=1`, but precompiled Arduino-ESP32 `sdkconfig.h` pins both NimBLE Host and Controller to **Core 0** (see §6). Do **NOT** flag the macro mismatch alone as a bug. | A concrete Core 0 preemption hazard or lock-inversion/race between Core 0 NimBLE callbacks (`BluetoothManager.h`) and Core 0 `AudioDSPTask` (Priority 20) or shared Core 1 `loopTask` state. |
   57: 
   58: ---
   59: 
   60: ## 6. Execution Context, Task Priority & Lock Matrix (`TARGET_LILYGO`)
   61: 
   62: Use this cross-file concurrency map when auditing single-function slices (`TWDT` is reconfigured at `5000 ms` with `trigger_panic = true` watching both `IDLE0` and `IDLE1` in `SystemBootloader.h` `run()`, and `AudioDSPTask` subscribes via `esp_task_wdt_add(NULL)`):
   63: 
   64: | Context / Task | Core | Priority | Stack | Placement / Role | Preemption & Synchronization Contract |
   65: | :--- | :---: | :---: | :---: | :--- | :--- |
   66: | **`AudioDSPTask`** (`src/dsp/AudioTask.h` `AudioDSPTask`, `src/core/SystemBootloader.h` `run()`) | **0** | **20** | `DSP_TASK_STACK_BYTES` (`16384` bytes / `16 KB` static) | `IRAM_ATTR` real-time I2S DMA + DSP block loop | Blocks on `i2s_channel_read`/`write` (`50 ms` timeout); error/idle branches MUST yield (`vTaskDelay`) and feed TWDT (`esp_task_wdt_reset()`). Reads `dspActiveState` & `activePitchLUT` lock-free (`acquire`); parks via `tryParkAudioTasks(500)` / `unparkAudioTasks(500)`. **Never** acquires `MidiRouter::paramMux`. |
   67: | **`USB_MSC_Task`** (`src/hardware/USBMscManager.h` `init()`, `usbMscWorkerTask()`) | **1** | **2** | `4096 B` | Background TinyUSB FATFS (`ffat`) sector flush & resume worker | Entered at boot only after `300 ms` hold with both `BOOT_SENSE_PIN` (`GPIO 0`) and `BLE_TOGGLE_PIN` (`GPIO 14`) `LOW`. Calls `ensureDSPPaused()` (`tryParkAudioTasks(500)` + `I2SManager::disableAndDestroyChannels()`) before `esp_partition_erase_range`/`write`, then resumes via `I2SManager::bringUpWithRetry()` + `unparkAudioTasks(500)`. |
   68: | **NimBLE Host & Controller** (`src/hardware/BluetoothManager.h`, `platformio.ini`) | **0** (`sdkconfig.h` override) | ESP-IDF BT (>1) | `sdkconfig.h` host stack | Dual-role BLE MIDI client/server (`max 3` conns) | `sdkconfig.h` defines `CONFIG_BT_NIMBLE_PINNED_TO_CORE=0` and `CONFIG_BT_CTRL_PINNED_TO_CORE=0`. Callbacks (`onConnect`, `onDisconnect`, `pedalNotifyCallback`, `onResult`, `onWrite`) enqueue MIDI (`xQueueSend(..., 0)`) or guard state with `isConnectingClient` / `connectingIsPedal` and `bleClientCharMutex`. |
   69: | **TinyUSB & `Control_Surface`** (`src/hardware/USBMscManager.h`, `platformio.ini`) | **1 / USB** | Driver (>1) | ESP-IDF TinyUSB | Native USB CDC/MIDI/MSC callbacks & `CS_USE_FREERTOS_THREAD` | `MSC` `read_cb`/`write_cb`/`start_stop_cb` run outside `loopTask` (`write_cb` can trigger `flush_cb()` on 4 KB sector rollover); `dspNeedsCommit` is `std::atomic<bool>` consumed via `exchange(false)` with lock-guarded `commitDSPState()`. |
   70: | **`loopTask`** (`setup()`/`loop()`, `src/core/main.cpp`, `platformio.ini`) | **1** | **1** | `16384 B` | UI (`TFT_eSPI`), ADC polling, BLE state machine, NVS, deferred actions | **Sole owner of 8-bit parallel `TFT_eSPI` / `DisplayManager` (`320x170` sprites).** Runs `BoardHAL::fetchADC()` (`adcLock` `std::atomic_flag`), `commitDSPState()`, `recoverDeadI2S()`, `SettingsManager` NVS saves, `executeModeSwitch()`/`executeSampleRateCycle()`, and `goToLightSleep()`. |
   71: | **`LUTUpdateTask`** (`src/dsp/LUTTask.h` `LUTUpdateTask`, `src/core/SystemBootloader.h` `run()`) | **1** | **1** | `LUT_TASK_STACK_BYTES` (`6144` bytes / `6 KB` static) | `IRAM_ATTR` async `16384`-float PSRAM pitch LUT builder (`15 ms` loop) | Locks `MidiRouter::paramMux` to copy `effectMemory[10]`, writes inactive `pitchLutBufferA`/`B`, issues release fence + atomic `activePitchLUT` swap and `pitchShiftFactor` update under `paramMux`, and parks via `dsp_is_paused` -> `lut_ack_parked`. |
   72: 
   73: ### Lock & Barrier Invariants
   74: - **`MidiRouter::paramMux` (`portMUX_TYPE` via `CriticalSectionGuard`, `src/core/SpinlockGuard.h`, `src/control/MidiRouter.h`):** Protects `effectMemory[10]`, `fxParams[10][5]`, and atomic `pitchShiftFactor` / `activePitchLUT` handoffs. **Forbidden inside `CriticalSectionGuard`:** `vTaskDelay`, `Serial`/`Serial0`, `TFT_eSPI`, `I2S`, `Preferences`/NVS/Flash writes, NimBLE TX, or heap allocation (`malloc`/`free`/`String`).
   75: - **`dspStates[2]` Double-Buffer (`src/core/SystemActions.h` `commitDSPState()`, `src/core/main.cpp` `loop()`):** Core 1 consumes `dspNeedsCommit.exchange(false)`, checks `dspAckCommit` inside `paramMux`, writes `&dspStates[dspWriteIndex]`, and publishes `dspActiveState` (`memory_order_release`); Core 0 reads `dspActiveState` (`memory_order_acquire`) without locking.
   76: - **Flash-Write DSP/LUT Park Barrier (`tryParkAudioTasks(500)` / `unparkAudioTasks(500)`):** Mandatory before raw SPI Flash erase/write (`ffat` MSC, `<Update.h>` OTA) or I2S channel teardown/reconfiguration via `I2SManager::bringUpWithRetry()`, aborting cleanly if parking times out so XIP cache disabling or channel teardown never faults active tasks.
   77: 
   78: ---
   79: 
   80: ## 7. Active `TARGET_LILYGO` File Scope vs. Ignored Archive Paths
   81: - **In-Scope Active Live Firmware (`40` files):** `platformio.ini` (`[env:lilygo-t-display-s3]`), `partitions_16MB.csv`, `include/tft_setup.h` (defines 8-bit parallel ST7789 pins and `TFT_BL 38` for `DisplayManager.h`), and the `37` live `src/**` headers/sources (excluding `src/hardware/BananaHardware.h` and disabled `src/system/StressTester.h`).
   82: - **Out-of-Scope Archive Paths (Ignore Completely):** `lib/esp-dsp/**` (410 vendored Espressif files), `src/hardware/BananaHardware.h`, `partitions.csv` (8 MB Banana Pi table), `src/system/StressTester.h` (`ENABLE_STRESS_TESTER` off), `Whammy_S3_MultiFX_User_Manual.pdf`, `VERSION.txt`, `CHANGELOG.md`, `scripts/**`, `test/**`, `.githooks/**`, `.vscode/**`, `include/README`, and `lib/README`.
   83: 
   84: ---
   85: 
   86: ## 8. Local Mode A -> Mode B Handoff & Disproof-First Contract
   87: - **Mode A (Static Triage) Gate:** Report only concrete live-rig candidates (`P0-Crash`, `P1-Freeze`, `P2-Risk`) with an exact `file:Lstart-Lend` citation and verbatim 3-8 line code quote. Tag every finding as `CONFIRMED` or `UNVERIFIED — NEEDS CROSS-FILE CHECK`, drop style nits or speculative risks, and cap output to the highest-signal candidates per slice.
   88: - **Mode B (Adversarial Audit) Disproof-First Rule:** Treat every Mode A seed as guilty of being a false positive until proven otherwise. First attempt to falsify each seed against `FP-01` through `FP-08`, the §6 Core/Task/Lock Matrix, and `HARDWARE_REF.md`. Promote a finding to the final report ONLY if a concrete `TARGET_LILYGO` live-rig trigger path survives disproof with a verified verbatim quote.
   89: - **Zero-Hallucination Quote Rule:** Any finding whose quoted snippet does not appear verbatim in the cited file is invalid and MUST be dropped before Stage 5 / final reporting.
```

### `CHANGELOG.md` (1917 bytes, 30 lines)
```markdown
    1: # MultiFX Firmware — Changelog
    2: 
    3: ## [1.0.6] — 2026-12-15
    4: ### Changed
    5: - Automated pre-commit firmware bump covering `AI_SNAPSHOT.md`, `scripts/__pycache__/bump_version.cpython-314.pyc`, `scripts/__pycache__/hil_soak_test.cpython-314.pyc`, `scripts/__pycache__/pio_version.cpython-314.pyc`, `scripts/__pycache__/verify_kicad_pinmap.cpython-314.pyc`.
    6: 
    7: ## [1.0.5] — 2026-12-14
    8: ### Changed
    9: - Automated pre-commit firmware bump covering `AI_SNAPSHOT.md`.
   10: 
   11: ## [1.0.4] — 2026-12-14
   12: ### Changed
   13: - Automated pre-commit firmware bump covering `.gitignore`, `build.log`.
   14: 
   15: ## [1.0.3] — 2026-12-13
   16: ### Changed
   17: - Automated pre-commit firmware bump covering `AUDIT_RULES.md`, `HARDWARE_REF.md`, `build.log`, `src/core/SystemActions.h`, `src/core/SystemBootloader.h`, `src/core/SystemState.cpp` (+7 more).
   18: 
   19: ## [1.0.2] — 2026-12-13
   20: ### Changed
   21: - Automated pre-commit firmware bump covering `build.log`, `src/control/MidiHandler.h`, `src/control/MidiRouter.h`, `src/core/SystemActions.h`, `src/core/SystemBootloader.h`, `src/core/SystemState.cpp` (+11 more).
   22: 
   23: ## [1.0.1] — 2026-12-11
   24: ### Changed
   25: - Automated pre-commit firmware bump covering `.gitignore`, `.vscode/tasks.json`, `logs/verify_build/verify_build_20261211_184624.log`, `platformio.ini`, `scripts/__pycache__/bump_version.cpython-314.pyc`, `scripts/__pycache__/hil_soak_test.cpython-314.pyc` (+25 more).
   26: 
   27: ## [1.0.0] — 2026-12-11
   28: ### Added
   29: - Canonical `VERSION.txt` release tracking (`-D FW_VERSION` via `scripts/pio_version.py`) and `.githooks/pre-commit` auto-versioning.
   30: - Five-layer automation suite: USB-MSC OTA deployment (`scripts/deploy_ota.sh`), zero-hardware build/static gate (`scripts/verify_build.sh`), host-native C++ DSP/MIDI unit tests (`test/test_native/test_main.cpp`), HIL USB-MIDI soak & core-dump decoder (`scripts/hil_soak_test.py`, `scripts/decode_coredump.sh`), and KiCad-to-firmware pinout verifier (`scripts/verify_kicad_pinmap.py`).
```

### `CLAUDE.md` (1198 bytes, 16 lines)
```markdown
    1: # MultiFX (ESP32-S3 / PlatformIO) — Claude Code Agent Guide
    2: 
    3: ## Workflow & Verification (Claude Code / CLI)
    4: - **Active Build Target:** LilyGO T-Display-S3 (`[env:lilygo-t-display-s3]`, `-D TARGET_LILYGO`, 16 MB QIO Flash `partitions_16MB.csv`, 8 MB Octal PSRAM, `include/tft_setup.h`) on the 4-layer `olekopyto/audiofx` carrier PCB (`PCM1808` ADC + `GY-PCM5102` DAC).
    5: - **Build & Static Gate:** Run `./scripts/verify_build.sh` (or `./scripts/verify_build.sh --quick --no-log` for doc/script changes) and `pio run -e lilygo-t-display-s3` before committing.
    6: - **Firmware Version Automation:** Canonical version lives in `VERSION.txt` (injected as `-D FW_VERSION` via `scripts/pio_version.py`; auto-bumped on commit via `scripts/bump_version.py` + `.githooks/pre-commit`).
    7: - **Audit Mode:** Strictly read-only during QA audits. Enforce `FP-01` through `FP-08`, §6 Core/Lock Matrix (including Core 0 NimBLE override), §7 exclusions, and §8 disproof-first verification from `AUDIT_RULES.md`.
    8: 
    9: ## Canonical Ground-Truth Imports
   10: Always load and enforce these project references before auditing or modifying firmware:
   11: 
   12: @AGENTS.md
   13: @GEMINI.md
   14: @AUDIT_RULES.md
   15: @HARDWARE_REF.md
   16: @notes/HW setup multiFX.md
```

### `GEMINI.md` (5715 bytes, 51 lines)
```markdown
    1: # GEMINI.md — MultiFX ESP32-S3 Online Audit & Project Guide
    2: 
    3: Primary repository instructions for **Google Gemini** and online chat AI auditors inspecting the `MultiFX` ESP32-S3 guitar multi-effects firmware.
    4: 
    5: ## 1. Mandatory Ground-Truth Files (Read First)
    6: Before answering any audit prompt (Stages 1 through 5) or reviewing firmware behavior, read and enforce:
    7: 1. **`AUDIT_RULES.md`** — Canonical read-only audit constraints, severity definitions (`P0-Crash`, `P1-Freeze`, `P2-Risk`), False-Positive Registry (`FP-01` through `FP-08`), §6 Core/Task/Priority/Lock Matrix, and §8 Mode A -> Mode B handoff contract.
    8: 2. **`HARDWARE_REF.md`** — Verified `LilyGO T-Display-S3` (`ESP32-S3R8`) schematic pin map, `GPIO 15` (`PWR_EN`) vs. `GPIO 38` (`TFT_BL`) power/backlight circuit, Mode 0 I2S routing, 16 MB flash partitions, and 64-byte alignment contract.
    9: 3. **`notes/HW setup multiFX.md`** — Passive 4-layer carrier PCB specification (`olekopyto/audiofx`: `+5VA` `CRE1S0505S3C` rail, self-biased `J201` input buffer, `PCM1808` I2S ADC, `GY-PCM5102` I2S DAC, and `ADC1` vs. `ADC2` control wiring).
   10: 
   11: ---
   12: 
   13: ## 2. Strict Target Scope & Hard Exclusions
   14: - **Active Target Hardware ONLY:** Audit **exclusively** code compiled and executed for **`[env:lilygo-t-display-s3]`** (`-D TARGET_LILYGO`, `ESP32-S3R8`, 16 MB QIO Flash, 8 MB Octal PSRAM, `ENABLE_SERIAL_DEBUG == 0`).
   15: - **Files & Directories to IGNORE Completely (Out of Scope):**
   16:   - `lib/esp-dsp/**` (410 vendored Espressif DSP source/test files — out of scope per `FP-06`; only verify that `src/` callers pass non-null, properly aligned buffers—64-byte PSRAM/DMA/DSP, 16-byte static task stacks/TCBs, >=8-byte `aes3` SIMD inputs—and valid element counts into `dsps_*` / `dspi_*`).
   17:   - `src/hardware/BananaHardware.h`, `partitions.csv`, and all `#ifdef TARGET_BANANA` / `#if !defined(TARGET_LILYGO)` branches (`FP-02`).
   18:   - `src/system/StressTester.h` (compile-time disabled unless `ENABLE_STRESS_TESTER` is set) and inactive `#if 0` or `#if ENABLE_SERIAL_DEBUG` blocks (`ENABLE_SERIAL_DEBUG` is `0` in `src/hardware/BoardHAL.h`).
   19:   - `Whammy_S3_MultiFX_User_Manual.pdf`, `VERSION.txt`, `CHANGELOG.md`, `scripts/**`, `test/**`, `.githooks/**`, `.vscode/**`, `include/README`, and `lib/README`.
   20: - **Non-Live States to IGNORE Completely:**
   21:   - **Knob / Editor Mode:** `isKnobEditMode`, `showKnobModeScreen`, `"knobEditMode"` NVS flag, and the intentional `ESP.restart()` toggle in `src/control/InputManager.h` (`FP-05`).
   22:   - **Saving Screens:** `showSavingScreen`, `"SAVING NVS"` / `"SAVE COMPLETE"` UI banners, and the manual NVS save UI flow (`manualSaveRequested` in `src/core/main.cpp`, `src/control/InputManager.h`, `src/system/DisplayManager.h`).
   23:   - Cosmetic UI rendering details and minor single-scalar parameter zipper noise (`FP-04`).
   24: 
   25: ---
   26: 
   27: ## 3. Active `TARGET_LILYGO` File Manifest (5-Stage Live-Rig Audit Map)
   28: 
   29: Only the **40 active build/source files** below (`3` config files + `37` live `src/` files) belong to the `TARGET_LILYGO` live-performance firmware:
   30: 
   31: - **Build & Partition Configuration (`3` files):** `platformio.ini` (`[env:lilygo-t-display-s3]`), `partitions_16MB.csv`, `include/tft_setup.h`
   32: - **Stage 1 — Architecture, Task Pinning, I2S/DMA & RTOS Priorities (`4` files):**
   33:   - `src/core/SystemBootloader.h`, `src/core/main.cpp`, `src/dsp/AudioTask.h`, `src/hardware/I2SManager.h`
   34: - **Stage 2 — Concurrency, Lock Invariants & Cross-Core Race Conditions (`10` files):**
   35:   - `src/core/SystemState.h`, `src/core/SystemState.cpp`, `src/core/SpinlockGuard.h`, `src/core/SystemActions.h`
   36:   - `src/dsp/LUTTask.h`, `src/dsp/LUTManager.h`
   37:   - `src/control/MidiRouter.h`, `src/control/MidiHandler.h`, `src/control/InputManager.h`, `src/control/PedalManager.h`
   38: - **Stage 3 — Memory Allocation, DSP Pipeline, Alignment & SIMD Safety (`14` files):**
   39:   - `src/dsp/AudioBufferManager.h`, `src/dsp/AudioPipeline.h`, `src/dsp/DSPEngine.h`, `src/dsp/effects/MonoPolyTracker.h`
   40:   - `src/dsp/effects/FX_Whammy.h`, `src/dsp/effects/FX_Freeze.h`, `src/dsp/effects/FX_Feedback.h`, `src/dsp/effects/FX_Harmony.h`, `src/dsp/effects/FX_Capo.h`, `src/dsp/effects/FX_Synth.h`, `src/dsp/effects/FX_Pad.h`, `src/dsp/effects/FX_Chorus.h`, `src/dsp/effects/FX_Swell.h`, `src/dsp/effects/FX_Vibrato.h`
   41: - **Stage 4 — Peripherals, BLE/USB Callbacks, Flash XIP Cache & Power Rails (`9` `src/` files + `include/tft_setup.h`):**
   42:   - `include/tft_setup.h` (8-bit parallel ST7789 pin map & `TFT_BL 38`), `src/hardware/BoardHAL.h`, `src/hardware/PowerManager.h`, `src/hardware/BluetoothManager.h`, `src/hardware/USBMscManager.h`
   43:   - `src/system/DisplayManager.h`, `src/system/FirmwareManager.h`, `src/system/SettingsManager.h`, `src/system/TelemetryManager.h`, `src/system/SerialMonitor.h`
   44: - **Stage 5 — Final Consolidated Live-Rig Audit Report:** Deduplicate Stage 1–4 findings, filter against `FP-01` through `FP-08` and non-live exclusions, sort strictly by `P0-Crash`, `P1-Freeze`, and `P2-Risk`, and issue a `GO` / `NO-GO` Live-Gig Readiness Verdict.
   45: 
   46: ---
   47: 
   48: ## 4. Proof & Multi-Stage Response Protocol for Chat AIs
   49: 1. **Read-Only Mode:** Do not modify files or output full file rewrites; propose minimal drop-in C++ fixes only when requested.
   50: 2. **Exact Symbol + Verbatim Quote Citations:** Because uploaded repository files are unnumbered, cite every finding with **exact relative file path + class/function symbol + a verbatim 3–8 line C++ code quote** (never guess line numbers from memory).
   51: 3. **Respect Multi-Stage Stopping Gates:** In multi-stage audits, analyze only the current stage's scope, do not generate the final consolidated report early, and end each stage response with the exact completion sentence requested by the user's prompt.
```

### `HARDWARE_REF.md` (10490 bytes, 81 lines)
```markdown
    1: # MultiFX Hardware & Library Reference (LilyGO T-Display-S3)
    2: 
    3: Verified against `T_Display_S3.pdf` (`T_Display_S3.SchDoc`, dated `4/29/2024`, `U2 = ESP32_S3R8`) and `platformio.ini` (`[env:lilygo-t-display-s3]`).
    4: Use this file alongside `AUDIT_RULES.md` to catch real hardware, power-rail, pin-sharing, and ESP-IDF v6.1.1 API bugs without false positives.
    5: 
    6: ---
    7: 
    8: ## 1. SoC, Memory & Reserved Pins (`U2 = ESP32_S3R8`, `U3 = W25Q128JV`)
    9: - **MCU:** `ESP32-S3R8` (240 MHz dual-core Xtensa LX7, 40 MHz crystal `U1`, 8 MB integrated Octal PSRAM @ 80 MHz, `qio_opi`).
   10: - **Flash:** `U3` = `W25Q128JV` (16 MB QIO Flash @ 80 MHz) wired to `SPICS0`, `SPICLK`, `SPID`, `SPIQ`, `SPIWP`, `SPIHD` (`GPIO 26–32`) on `VDD_SDIO`.
   11: - **Reserved / Do-Not-Use Pins (`GPIO 26–37`):** `GPIO 26–32` drive QIO Flash (`U3`); `GPIO 33–37` (pins 38–42) are reserved for internal Octal PSRAM (marked NC on `U2`). Never assign `GPIO 26–37` in firmware.
   12: - **Strapping Pins:** `GPIO 0` (Boot mode, `S2` + `R1 10K` pull-up), `GPIO 3` (JTAG signal source; used as `par1` ADC1 input on `P2-9`), `GPIO 45` (`ESP_LCD_D4`), `GPIO 46` (`ESP_LCD_D5`).
   13: 
   14: ---
   15: 
   16: ## 2. Power Entry, Battery Switching & `GPIO 15` (`PWR_EN`) — CRITICAL
   17: - **Always-On Logic Rail (`VDD3V3`):**
   18:   - USB Type-C (`U5` `VBUS`) feeds `+5V` through Schottky diode `D3` (`1N5819`).
   19:   - Battery (`P3` -> `R10` 5V/2A fuse -> `VBAT` 3.7–4.2 V) feeds `+5V` through P-MOSFET `Q4` (`SI2307`, auto-cut off when `VBUS` is present via `R14 100K`).
   20:   - Charger `U6` (`TP4065`, `R13 = 2K`, `IBAT = 580 mA`, `LED1` Red on `CHRG`) charges `VBAT` from `VBUS`.
   21:   - LDO `U7` (`AP2112K-3.3V` / `RT9013`, 600 mA) regulates `+5V` -> **`VDD3V3`** (always powers `ESP32_S3R8` and ST7789 logic on `CN1` pin 2).
   22: - **Switched `V3V` & `BAT` Rail (`GPIO 15` = `PWR_EN`):**
   23:   - Schematic note verbatim: **`Battery power must set IO15 to HIGH`**.
   24:   - `VBUS` (`D1` `1N4148`) OR `PWR_EN` (`GPIO 15` via `D2` `1N4148` -> `R5 10K`) drives NPN `Q1` (`PMBT3904`), which pulls down the gates of two P-MOSFETs:
   25:     - **`Q3` (`SI2301`):** switches `VDD3V3` -> **`V3V`** (powers LCD backlight driver `U4` `AW9364DNR` `VIN`, LCD connector `CN1` pin 20 `V3V`, and green power `LED8`).
   26:     - **`Q2` (`SI2301`):** switches `VBAT` -> **`BAT`** (feeds the battery ADC divider `R2`/`R4`).
   27:   - **Firmware Audit Implications:**
   28:     1. **On USB (`VBUS` present):** `D1` holds `Q1` ON continuously regardless of `GPIO 15`. Calling `digitalWrite(15, LOW)` does **NOT** shut off `V3V` or blank the backlight—only **`GPIO 38` (`ESP_LCD_BLK` -> `U4` `AW9364DNR` `EN` pin 2)** turns off the backlight on both USB and battery.
   29:     2. **On Battery (`VBUS` absent):** Setting `GPIO 15 LOW` cuts both `V3V` (LCD `CN1` pin 20 + `U4` backlight) and `BAT` (`BAT_ADC` on `GPIO 4` drops to 0 V). When `GPIO 15` returns `HIGH`, verify whether the ST7789 panel needs re-initialization or backlight re-enable (`GPIO 38`).
   30: 
   31: ---
   32: 
   33: ## 3. Complete T-Display-S3 Pin Map vs. MultiFX Assignment
   34: 
   35: | GPIO | Schematic Net & On-Board Circuit (`T_Display_S3.pdf`) | Header / Conn | MultiFX Assignment (`TARGET_LILYGO`) | Audit / Conflict Notes |
   36: | :--- | :--- | :--- | :--- | :--- |
   37: | **0** | `GPIO0`, `S2` BOOT button + `R1 10K` pull-up to `VDD3V3` | On-board | `BOOT_SENSE_PIN` (`INPUT_PULLUP`) | Strapping pin; active-LOW button. |
   38: | **1** | `GPIO1` (`ADC1_CH0`) | `P2-11` | `pb1` (`analogRead(1)` / `ADC_CHANNEL_0`) | Safe ADC1 input. |
   39: | **2** | `GPIO2` (`ADC1_CH1`) | `P2-10` | `pb2` (`analogRead(2)` / `ADC_CHANNEL_1`) | Safe ADC1 input. |
   40: | **3** | `GPIO3` (`ADC1_CH2`, strapping pin) | `P2-9` | `par1` (`analogRead(3)` / `ADC_CHANNEL_2`) | Safe ADC1 input (default eFuses). |
   41: | **4** | `BAT_ADC` (`ADC1_CH3`): `BAT` -> `R2 100K 1%` / `R4 100K 1%` + `C13 10nF` -> `GND` | On-board | Battery sense (`analogRead(4)` / `ADC_CHANNEL_3`) | Exact 2:1 divider; reads 0 V on battery if `GPIO 15` is `LOW`. |
   42: | **5–9** | `ESP_LCD_RES` (5), `CS` (6), `D/C` (7), `WR` (8), `RD` (9) | `CN1` 5–9 | `TFT_eSPI` parallel control (`tft_setup.h`) | Matches schematic 100%. |
   43: | **10** | `GPIO10` (`ADC1_CH9`) | `P2-8` | `pb3` (`analogRead(10)` / `ADC_CHANNEL_9`) | Safe ADC1 input. |
   44: | **11–13** | `GPIO11`, `GPIO12`, `GPIO13` (`ADC2_CH0..2`) | `P2-7..5` | Unused in `TARGET_LILYGO` (`PK2..PK4` pots on `audiofx` PCB) | **`ADC2` pins** (cannot be added to `ADC1`-only `adc_continuous` DMA; inactive while Wi-Fi/BT active). |
   45: | **14** | `KEY`, `S3` user button + `R3 100K` pull-up + `C14 100nF` | On-board | `BLE_TOGGLE_PIN` (`INPUT_PULLUP`) | Active-LOW hardware-debounced button. |
   46: | **15** | `PWR_EN` (`XTAL_32K_P`) -> `D2` -> `Q1` -> `Q2`/`Q3` | On-board | `pinMode(15, OUTPUT)` / `HIGH` (`main.cpp`, `DisplayManager.h`) | Held `HIGH` so `V3V` and `BAT_ADC` stay powered; `SystemActions.h` toggles only `GPIO 38` (`TFT_BL`). |
   47: | **16** | `ESP_TP_INT` + **`RINT 100K` pull-up** to `VDD3V3` | `P1-5`, `CN1-29` | Unused in `TARGET_LILYGO` (`PK5` pot on `audiofx` PCB) | **`ADC2_CH5`** + on-board `100 kOhm` `RINT` pull-up & optional touch INT. |
   48: | **17** | `II2C_SCL` + **`RIIC 10K` pull-up** to `VDD3V3` | `P1-7`, `CN1-27` | **I2S `DIN`** (external ADC -> ESP32) | 10 kOhm on-board pull-up present; **collides if Touch LCD variant is fitted**. |
   49: | **18** | `II2C_SDA` + **`RIID 10K` pull-up** to `VDD3V3` | `P1-8`, `CN1-28` | **I2S `WS`** (ESP32 -> ADC/DAC) | 10 kOhm on-board pull-up present; **collides if Touch LCD variant is fitted**. |
   50: | **19–20** | `ESP_USB_DM` (19), `ESP_USB_DP` (20) | `U5` USB-C | Native TinyUSB (`ARDUINO_USB_MODE=0`, CDC/MIDI/MSC) | Dedicated USB D-/D+. |
   51: | **21** | `ESP_TP_RESET` | `P1-6`, `CN1-26` | **I2S `DOUT`** (ESP32 -> PCM5102A DAC) | Free on non-touch LCD; **collides if Touch LCD variant is fitted**. |
   52: | **26–37** | Internal QIO Flash (`U3`) & Octal PSRAM | Internal | Unused | **Reserved — never touch.** |
   53: | **38** | `ESP_LCD_BLK` -> `U4` (`AW9364DNR`) `EN` pin 2 | On-board | `TFT_BL` (`DisplayManager::begin()`, `include/tft_setup.h`) | True backlight enable on both USB and battery. |
   54: | **39–42, 45–48** | `ESP_LCD_D0..D3` (39–42), `D4..D7` (45–48) | `CN1` 11–18 | `TFT_eSPI` 8-bit parallel bus (`tft_setup.h`) | Matches schematic 100%. |
   55: | **43** | `U0TXD` | `P1-10`, `CNC-3` | **I2S `MCLK`** (`BoardHAL.h` `init()`/`getI2SConfig()`, `PowerManager.h` `getI2SConfig()`) | `BoardHAL::init()` calls `Serial0.end()`; any `Serial0` init/write conflicts with `MCLK` (keep `CNC` JST unplugged). |
   56: | **44** | `U0RXD` | `P1-9`, `CNC-4` | **I2S `BCLK`** (`BoardHAL.h` `init()`/`getI2SConfig()`, `PowerManager.h` `getI2SConfig()`) | Same UART0/`CNC` sharing as GPIO 43. |
   57: 
   58: ---
   59: 
   60: ## 4. External Audio Front-End & Pinned Software Stack
   61: - **Carrier PCB & Analog Front-End (`notes/HW setup multiFX.md`, `olekopyto/audiofx` 4-layer PCB):**
   62:   - **Analog Rail (`PSU`):** `PS1` (`CRE1S0505S3C`) + `L1`/`L2` (`4.7 uH`) generates `+5VA` (note: `L1.1` is wired to `+3.3V` instead of `+5V`, and `-VIN`/`-VOUT` tie to `GND`).
   63:   - **Input & ADC (`Input`):** `J12` TRS Tip -> `R8` (`10 kOhm`) -> `R9` (`100 kOhm`) + `C20` (`1 nF`) -> `C1` (`47 nF`) -> self-biased `Q1` (`J201`, `R2 1 MOhm` to `GND`, `R1 10 kOhm` source load) -> `C2` (`100 nF`) -> `M1` (`PCM1808` `LIN`, 24-bit I2S slave; `DIN` on `GPIO 17`, `MCLK` 384x via `33 Ohm` `R12` on `GPIO 43`, `BCLK` via `33 Ohm` `R10` on `GPIO 44`, `WS` on `GPIO 18`).
   64:   - **DAC & Output (`Output`):** `GY-PCM5102` (`J1`, `XSMT` tied to `3V3`, `DOUT` on `GPIO 21`, `BCLK` via `33 Ohm` `R11` on `GPIO 44`, `WS` on `GPIO 18`) -> `J5` post-filter (`470 Ohm + 2.2 nF` on module) -> `SW1` (`SP3T`) -> `J11` TRS jack.
   65: - **Pinned Platform & Libraries (`platformio.ini` `[env:lilygo-t-display-s3]`):**
   66:   - `pioarduino/platform-espressif32` **`61.04.00`** (Arduino-ESP32 v4.0.0 / **ESP-IDF v6.1.1**): uses `driver/i2s_std.h` (`i2s_new_channel`, `i2s_channel_init_std_mode`, `i2s_channel_register_event_callback`, `i2s_channel_enable`/`disable`/`del`), `esp_adc/adc_continuous.h`, and `esp_task_wdt_reconfigure` (`5000 ms`, `idle_core_mask = (1<<0)|(1<<1)`).
   67:   - `Control-Surface` **`#2.1.2`** (`-D CS_USE_FREERTOS_THREAD=1`), `bodmer/TFT_eSPI` **`^2.5.43`** (8-bit parallel ST7789), `h2zero/NimBLE-Arduino` (`sdkconfig.h` sets `CONFIG_BT_NIMBLE_PINNED_TO_CORE=0` and `CONFIG_BT_CTRL_PINNED_TO_CORE=0` on Core 0, max 3 connections), and vendored `lib/esp-dsp` (`aes3` FFT uses 8-byte `ee.ldf.64.ip` loads and biquad uses 4-byte loads; `src/` uses **64-byte alignment**).
   68: 
   69: ---
   70: 
   71: ## 5. Flash Partition Table & Memory Alignment Contract
   72: - **16 MB QIO Flash Partition Map (`partitions_16MB.csv`, `[env:lilygo-t-display-s3]`):**
   73:   - `nvs` (`data/nvs`, `0x9000`, `0x5000` / `20 KB`) — `Preferences` storage (`sampleRate`, `latMode`, `pb2Wiper`, `fbIdx`, `AppSettings` `dspData`).
   74:   - `otadata` (`data/ota`, `0xE000`, `0x2000` / `8 KB`) — active OTA boot slot metadata.
   75:   - `app0` (`app/ota_0`, `0x10000`, `0x400000` / `4 MB`) & `app1` (`app/ota_1`, `0x410000`, `0x400000` / `4 MB`) — dual OTA firmware slots (`<Update.h>` in `FirmwareManager.h`).
   76:   - `ffat` (`data/fat`, `0x810000`, `0x7E0000` / `7.875 MB`, `2016` x `4096 B` sectors) — FATFS volume exposed via TinyUSB MSC (`USBMscManager.h`) and checked at boot for staged `.bin` OTA images.
   77:   - `coredump` (`data/coredump`, `0xFF0000`, `0x10000` / `64 KB`) — panic core-dump partition.
   78: - **Cache-Line, DMA & ESP32-S3 SIMD Alignment (`platformio.ini` `[env:lilygo-t-display-s3]`, `AudioBufferManager.h`, `SystemBootloader.h`, `SystemState.cpp`):**
   79:   - `CONFIG_ESP32S3_DATA_CACHE_LINE_64B=y` and `CONFIG_ESP32S3_INSTRUCTION_CACHE_LINE_64B=y` (`32 KB` I-cache) enforce **64-byte** cache lines on `ESP32-S3R8` Octal PSRAM/QIO Flash.
   80:   - `lib/esp-dsp` `aes3` SIMD functions require aligned non-null pointers (8-byte alignment for `dsps_fft2r_fc32_aes3_`, 4-byte for `dsps_biquad_f32_aes3`; misalignment causes `LoadStoreAlignment` panic). Firmware enforces three intentional alignment tiers: **64-byte** (`heap_caps_aligned_alloc(64, ...)` and `__attribute__((aligned(64)))`) for PSRAM buffers (`sramPitchLow`, `sramPitchHigh`, `delayBuffer`, `pitchLutBufferA/B`), internal DSP buffers, I2S DMA buffers, and static DMA/telemetry globals; **16-byte** (`heap_caps_aligned_alloc(16, ...)`) for static FreeRTOS task stacks/TCBs in `SystemBootloader.h`; and **>=8-byte** minimum for `aes3` SIMD inputs.
   81:   - Raw SPI Flash erase/write (`ffat` MSC sectors, OTA `Update.write`) disables XIP cache across **both** cores; `AudioDSPTask` and `LUTUpdateTask` MUST be parked (`dsp_ack_parked && lut_ack_parked`) beforehand.
```

### `include/tft_setup.h` (642 bytes, 36 lines)
```cpp
    1: #pragma once
    2: 
    3: // --- T-Display-S3 Parallel 8-Bit Configuration ---
    4: #define ST7789_DRIVER
    5: #define INIT_SEQUENCE_3
    6: #define CGRAM_OFFSET
    7: #define TFT_RGB_ORDER TFT_BGR
    8: #define TFT_INVERSION_ON
    9: #define TFT_PARALLEL_8_BIT
   10: 
   11: #define TFT_WIDTH  170
   12: #define TFT_HEIGHT 320
   13: 
   14: #define TFT_CS   6
   15: #define TFT_DC   7
   16: #define TFT_RST  5
   17: #define TFT_WR   8
   18: #define TFT_RD   9
   19: 
   20: #define TFT_D0   39
   21: #define TFT_D1   40
   22: #define TFT_D2   41
   23: #define TFT_D3   42
   24: #define TFT_D4   45
   25: #define TFT_D5   46
   26: #define TFT_D6   47
   27: #define TFT_D7   48
   28: 
   29: //#define TFT_BL   38
   30: //#define TFT_BACKLIGHT_ON 1
   31: 
   32: #undef TFT_BL
   33: #define TFT_BL 38
   34: 
   35: #define LOAD_GLCD
   36: #define LOAD_FONT2
```

### `lib/esp-dsp/CHANGELOG.md` (4096 bytes, 193 lines)
```markdown
    1: # Esp-dsp Changelog
    2: 
    3: All notable changes to this project will be documented in this file.
    4: 
    5: The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
    6: and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).
    7: 
    8: ## [1.8.2] 2026-05-11
    9: ### Fixed
   10: - Row dot product calculation for int8
   11: 
   12: ## [1.8.1] 2026-04-19
   13: ### Added
   14: - Row dot product calculation for int8
   15: - Matrix with int8 vector multiplication
   16: 
   17: 
   18: ## [1.8.0] 2026-04-07
   19: ### Added
   20: - Support for esp32s31
   21: 
   22: ## [1.7.1] 2026-03-06
   23: ### Added
   24: - Spell check
   25: 
   26: ### Fixed
   27: - Fix for build EKF with IDF 6.0
   28: - Update ranges in tests to pass for target linux
   29: - Bugfix fird f32 for esp32s3
   30: 
   31: ## [1.7.0] 2025-06-15
   32: ### Added
   33: - Multirate FIR filter
   34: - Resampler based on Multirate FIR  
   35: 
   36: ## [1.6.3] 2025-05-19
   37: ### Fixed
   38: - FFT2R test case typo
   39: - IIR filter remove legacy a++
   40: 
   41: 
   42: ## [1.6.2] 2025-04-28
   43: ### Fixed
   44: - FFT2R output buffer overrun is fixed
   45: 
   46: ## [1.6.1] 2025-04-17
   47: ### Changed
   48: - The fft4r added function with the same name as for esp32 to be compatible with precompiled libraries
   49: 
   50: ## [1.6.0] 2025-04-16
   51: ### Added
   52: - IIR filter for stereo data processing
   53: - Add DCT-IV and DST-IV 
   54: 
   55: ### Changed
   56: - Improvements for FFT2R and FFT4R for esp32 and esp32s3
   57: - Update 3D graphics applications for M5Stack Core S3 board  
   58: - Bugfix for SNR calculation: free array in case of error 
   59: - Bugfix for determinant calculation in mat.cpp 
   60: - Bugfix esp32s3 sub/mul s8/s16
   61: - Bugfix - definition in fft4_fc32 for esp32p4
   62: - Bugfix for IIR esp32p4
   63: 
   64: ### Removed
   65: 
   66: ## [1.5.2] 2024-08-16
   67: 
   68: ### Changed
   69: - Add esp32p4 chip to chip list into main readme
   70: 
   71: ### Added
   72: - CI test build for Clang
   73: 
   74: ### Removed
   75: 
   76: ## [1.5.1]  2024-08-2
   77: 
   78: ### Added
   79: - Added support for esp32p4 chip
   80: 
   81: ## [1.4.14] 2024-07-31
   82: 
   83: ### Added
   84: - 2D convolution added
   85: 
   86: ## [1.4.13] 2024-05-08
   87: 
   88: ### Added
   89: - ci: add tests for IDF release 5.3
   90: 
   91: ## [1.4.12] 2024-03-21
   92: 
   93: ### Added
   94: - ci: add pre-commit hooks
   95: 
   96: ### Changed
   97: - dock: list of supported targets updated 
   98: 
   99: ## [1.4.11] 2024-02-21
  100: 
  101: ### Added
  102: - Fixed point functions mul/add/sub for esp32 and esp32s3
  103: 
  104: ## [1.4.10] 2023-11-30
  105: 
  106: ### Added
  107: - Demo application for ESP32-S3-BOX-Lite Board
  108: 
  109: ## [1.4.9] 2023-11-09
  110: 
  111: ### Added
  112: - New methods for Mat class to support sub-matrix operations
  113: 
  114: ## [1.4.8] 2023-10-16
  115: 
  116: ### Added
  117: - Audio amplifier application for the esp32-LyraT board
  ... (13 middle lines omitted in --sliced mode) ...
  131: - In dsps_fird_f32() function the coefficients order changed to backward order
  132: 
  133: ## [1.4.5] 2023-07-11
  134: 
  135: ### Added
  136: - Application for Azure IoT board
  137: - Add Esp32-LyraT board application 
  138: 
  139: ## [1.4.4] 2023-07-03
  140: 
  141: ### Changed
  142: - Update documentation build
  143: 
  144: ## [1.4.1] 2023-06-30
  145: 
  146: ### Fixed
  147: - Add Bi-Quad for esp32s3 into common CMakeLists.txt 
  148: 
  149: 
  150: ## [1.4.0] 2023-03-29
  151: 
  152: ### Added
  153: - Complex signal generator dsps_cplx_gen()
  154: - FIR f32 filter optimized for esp32s3
  155: - Memcpy and Memset optimized for esp32s3
  156: 
  157: ### Fixed
  158: - Fix in tests to pass
  159: - Minimum coefficient length for fird_s16
  160: - Include malloc.h into dsps_fft4r_fc32_ansi.c
  161: - Fix for calculation length for dsps_corr_f32_axxx
  162: 
  163: ### Changed
  164: 
  165: ### Removed
  166: 
  167: ## [1.3.0] 2023-03-10
  168: 
  169: ### Added
  170: 
  171: - Fixed point FIR filter with decimation
  172: - Update tag to 1.2.1 for component manager
  173: - Extend dsp_power_of_two() to 32-bit value 
  174: 
  175: ### Fixed
  176: 
  177: - add various links to idf_component.yml, exclude unnecessary files
  178: - cmake: update component CMakeLists.txt file syntax to IDF v4.x+
  179: - docs: move instructions for contributors into CONTRIBUTING.md
  180: - docs: update README.md to use IDF component manager for installation
  181: - drop IDF v4.0 and v4.1 support, add a CI build with IDF release/v5.0
  182: - examples: remove GNU Make instructions from README files
  183: - examples: allow examples to be installed from the component manager
  184: - Fix for fft_cplx2reC_f32 function
  185: - Wno-format-fix related errors
  186: - Wrong path for extra component directory
  187: 
  188: ### Changed
  189: 
  190: ### Removed
  191: 
  192: ## [1.2.0] 2022-09-22
  193: 
```

### `lib/esp-dsp/CONTRIBUTING.md` (3329 bytes, 70 lines)
```markdown
    1: # Contributing
    2: 
    3: Contributions to ESP-DSP project in the form of pull requests, bug reports, and feature requests are welcome!
    4: 
    5: This document covers various topics related to contributions to the ESP-DSP projects. Please read it if you plan to submit a PR!
    6: 
    7: ## CLA
    8: 
    9: We require accepting the contributor's license agreement for all pull requests. When opening a pull request the first time you will be prompted to sign the CLA by the [CLA Assistant](https://cla-assistant.io/) service.
   10: 
   11: ## Large-scale Changes
   12: 
   13: If you'd like to propose a change to the existing APIs or a large-scale refactoring of the implementation, we recommend opening an issue first to discuss this.
   14: 
   15: ## Pre-commit hooks
   16: 
   17: ESP-DSP project uses [pre-commit hooks](https://pre-commit.com/) to perform code formatting and other checks when you run `git commit`.
   18: 
   19: To install pre-commit hooks, run `pip install pre-commit && pre-commit install`. 
   20: 
   21: ## Updating the Benchmarks Table
   22: 
   23: The benchmarks table [esp-dsp-benchmarks.rst](docs/esp-dsp-benchmarks.rst) contains benchmarks for ESP32 and ESP32-S3 CPUs. The benchmarks are collected with compiler optimizations for speed (-Os) and for size (-O2). This table may need to be updated if you have changed the implementations of some of the functions.
   24: 
   25: To build this table:
   26: 
   27: - Build the test application in the `test_app` directory.
   28: - Run "DSP Benchmarks data" test and copy the output into the CSV file [docs/esp_bm_results.csv](docs/esp_bm_results.csv).
   29: - Run the [docs/build_bm_table.py](docs/build_bm_table.py) script to update the benchmarks table [esp-dsp-benchmarks.rst](docs/esp-dsp-benchmarks.rst).
   30: 
   31: If you have added new functions, modify the [benchmarks test](test/test_dsp.c) to call these new functions.
   32: 
   33: ## Supported IDF Versions
   34: 
   35: The component is expected to be usable with multiple supported IDF versions. You can find the list in the [CI workflow file](.gitlab-ci.yml).
   36: 
   37: Note that for compatibility reasons, the component has to support the legacy GNU Make build system which was present up until ESP-IDF v5.0. Remember to add or update `component.mk` and `Makefile` files when adding or changing examples. GNU Make support can be removed from ESP-DSP when IDF v4.4 maintenance period expires.
   38: 
   39: ## Releasing a new version
   40: 
   41: Maintainers should follow the steps below to release a new version of ESP-DSP component. Assuming the new version is `vX.Y.Z`:
   42: 
   43: 1. Ensure you are on the latest `master` branch, then create a new branch:
   44:    ```bash
   45:    git checkout master
   46:    git pull --ff-only origin master
   47:    git checkout -b update_version_vX.Y.Z
   48:    ```
   49: 1. Update the version in [idf_component.yml](idf_component.yml):
   50:    ```yml
   51:    version: "X.Y.Z"
   52:    ```
   53: 1. Commit the changes:
   54:    ```bash
   55:    git add idf_component.yml
   56:    git commit -s -m "version: update to vX.Y.Z"
   57:    ```
   58: 1. Create the new tag:
   59:    ```bash
   60:    git tag -s -a -m "vX.Y.Z" vX.Y.Z
   61:    ```
   62: 1. Push the tag and the branch to the internal repository:
   63:    ```bash
   64:    git push origin update_version_vX.Y.Z
   65:    git push origin vX.Y.Z
   66:    ```
   67: 1. Create the merge request, get it reviewed and merged.
   68: 1. CI will automatically push the tag to Github and will upload the new version to the IDF Component Registry.
   69: 1. Go to https://github.com/espressif/esp-dsp/releases and create a release from the tag vX.Y.Z.
   70: 1. Write the release notes and publish the release.
```

### `lib/esp-dsp/README.md` (5024 bytes, 82 lines)
```markdown
    1: [![Component Registry](https://components.espressif.com/components/espressif/esp-dsp/badge.svg)](https://components.espressif.com/components/espressif/esp-dsp)
    2: 
    3: # Espressif DSP Library
    4: 
    5: ESP-DSP is the official DSP library for all Espressif chips. The library contains optimized functions for [ESP32](https://espressif.com/en/products/hardware/esp32/overview), [ESP32-S3](https://espressif.com/en/products/hardware/esp32s3/overview) and [ESP32P4](https://www.espressif.com/en/products/socs/esp32-p4) chips. 
    6: 
    7: ## Overview
    8: 
    9: ESP-DSP is intended to be used as an [ESP-IDF](https://github.com/espressif/esp-idf) component. For the introduction to ESP-IDF, refer to the [ESP-IDF Programming Guide](https://docs.espressif.com/projects/esp-idf/en/latest/).
   10: 
   11: The ESP-DSP library includes implementations of the following functions:
   12: - Matrix multiplication: [reference](https://docs.espressif.com/projects/esp-dsp/en/latest/esp-dsp-apis.html#matrix-operations-apis)
   13: - Dot product: [reference](https://docs.espressif.com/projects/esp-dsp/en/latest/esp-dsp-apis.html#dot-product), [example](https://github.com/espressif/esp-dsp/tree/master/examples/dotprod)
   14: - FFT: [reference](https://docs.espressif.com/projects/esp-dsp/en/latest/esp-dsp-apis.html#fft), [example](https://github.com/espressif/esp-dsp/tree/master/examples/fft)
   15: - IIR: [reference](https://docs.espressif.com/projects/esp-dsp/en/latest/esp-dsp-apis.html#iir), [example](https://github.com/espressif/esp-dsp/tree/master/examples/iir)
   16: - FIR: [reference](https://docs.espressif.com/projects/esp-dsp/en/latest/esp-dsp-apis.html#fir)
   17: - Vector math operations: [reference](https://docs.espressif.com/projects/esp-dsp/en/latest/esp-dsp-apis.html#math)
   18: - Kalman filter: [reference](https://docs.espressif.com/projects/esp-dsp/en/latest/esp-dsp-apis.html#kalman)
   19: 
   20: Many of the library functions are written in assembly and are optimized for the CPU configuration used in the ESP32. In addition to the optimized implementations, reference implementations written in ANSI C are provided.
   21: 
   22: Function implementations are provided for single precision floating point (32-bit float), and 16-bit signed integers.
   23: 
   24: ## Documentation
   25: 
   26: - [ESP-DSP Overview](https://docs.espressif.com/projects/esp-dsp/en/latest/esp-dsp-library.html)
   27: - [ESP-DSP API Reference](https://docs.espressif.com/projects/esp-dsp/en/latest/esp-dsp-apis.html)
   28: - [ESP-DSP Benchmarks](https://docs.espressif.com/projects/esp-dsp/en/latest/esp-dsp-benchmarks.html)
   29: 
   30: Documentation found in the above links is automatically generated from the contents of this repository. If you find that some information is missing or incomplete, please report an issue.
   31: 
   32: ## Installation and Usage
   33: 
   34: The ESP-DSP library is a component for the [ESP-IDF build system](https://docs.espressif.com/projects/esp-idf/en/latest/api-guides/build-system.html).
   35: 
   36: The recommended way to use the component is to install it from the [IDF Component Registry](https://components.espressif.com/components/espressif/esp-dsp).
   37: 
   38: ### Adding ESP-DSP component to an existing project
   39: 
   40: In the project directory, run:
   41: ```bash
   42: idf.py add-dependency "espressif/esp-dsp"
   43: ```
   44: This will add the esp-dsp component as a dependency to the `main` component of your project. You can also add it by editing the `idf_component.yml` file manually.
   45: 
   46: ### Downloading ESP-DSP examples
   47: 
   48: You can download the example projects from the IDF Component Registry website or use the `idf.py create-project-from-example` command. For example:
   49: 
   50: ```bash
   51: idf.py create-project-from-example "espressif/esp-dsp:basic_math"
   52: ```
   53: 
   54: Please refer to the [IDF Component Registry](https://components.espressif.com/components/espressif/esp-dsp) for the download links and the instructions.
   55: 
   56: You can also use Git to clone this repository and find all the examples in the `examples/` subdirectory. For the list of the examples, please see [README.md](examples/README.md) in the examples directory.
   57: 
   58: ### Building and running ESP-DSP examples
   59: 
   60: Build, flash and monitor as this is usually done for ESP-IDF projects:
   61: 
   62: ```bash
   63: idf.py -p PORT flash monitor
   64: ```
   65: 
   66: where `PORT` is the UART port name of your development board, such as `/dev/ttyUSB0` or `COM1`. 
   67: 
   68: Note that you need to set up ESP-IDF before building the project. Refer to the [ESP-IDF Getting Started Guide](https://docs.espressif.com/projects/esp-idf/en/latest/get-started/index.html) if you don't have the environment set up yet.
   69: 
   70: ## Reporting Issues
   71: 
   72: If you have found an issue in ESP-DSP, or wish to submit an enhancement request, please use the [Issues](https://github.com/espressif/esp-dsp/issues) section on Github.
   73: 
   74: For general questions related to this library, please use the [esp32.com forum](https://esp32.com/).
   75: 
   76: ## Contributing to ESP-DSP
   77: 
   78: Please check [CONTRIBUTING.md](CONTRIBUTING.md) if you'd like to contribute to ESP-DSP.
   79: 
   80: ## Copyrights and License
   81: 
   82: All original source code in this repository is Copyright (C) 2018-2023 Espressif Systems. This source code is licensed under the Apache License 2.0 as described in the file LICENSE.
```

### `lib/esp-dsp/docs/issue_template.md` (3404 bytes, 80 lines)
```markdown
    1: ----------------------------- Delete below -----------------------------
    2: 
    3: If your issue is a general question, starts similar to "How do I..", or is related to 3rd party development kits/libs, please discuss this on our community forum at esp32.com instead.
    4: 
    5: INSTRUCTIONS
    6: ============
    7: 
    8: Before submitting a new issue, please follow the checklist and try to find the answer.
    9: 
   10: - [ ] I have read the documentation [ESP-IDF Programming Guide](https://docs.espressif.com/projects/esp-idf/en/latest/) and the issue is not addressed there.
   11: - [ ] I have updated my IDF branch (master or release) to the latest version and checked that the issue is present there.
   12: - [ ] I have searched the issue tracker for a similar issue and not found a similar issue.
   13: 
   14: If the issue cannot be solved after the steps before, please follow these instructions so we can get the needed information to help you in a quick and effective fashion.
   15: 
   16: 1. Fill in all the fields under **Environment** marked with [ ] by picking the correct option for you in each case and deleting the others.
   17: 2. Describe your problem.
   18: 3. Include [debug logs on the monitor](https://docs.espressif.com/projects/esp-idf/en/latest/get-started/idf-monitor.html#automatically-decoding-addresses) or the [coredump](https://docs.espressif.com/projects/esp-idf/en/latest/api-guides/core_dump.html).
   19: 4. Provide more items under **Other items if possible** can help us better locate your problem.
   20: 5. Use markup (buttons above) and the Preview tab to check what the issue will look like.
   21: 6. Delete these instructions from the above to the below marker lines before submitting this issue.
   22: 
   23: ----------------------------- Delete above -----------------------------
   24: 
   25: ## Environment
   26: 
   27: - Development Kit:      [ESP32-Wrover-Kit|ESP32-DevKitC|ESP32-PICO-Kit|ESP32-LyraT|ESP32-LyraTD-MSC|none]
   28: - Kit version (for WroverKit/PicoKit/DevKitC): [v1|v2|v3|v4]
   29: - Module or chip used:  [ESP32-WROOM-32|ESP32-WROOM-32D|ESP32-WROOM-32U|ESP32-WROVER|ESP32-WROVER-I|ESP32-WROVER-B|ESP32-WROVER-IB|ESP32-SOLO-1|ESP32-PICO-D4|ESP32]
   30: - IDF version (run ``git describe --tags`` to find it): 
   31:     // v3.2-dev-1148-g96cd3b75c
   32: - Build System:         [Make|CMake]
   33: - Compiler version (run ``xtensa-esp32-elf-gcc --version`` to find it):
   34:     // 1.22.0-80-g6c4433a
   35: - Operating System:     [Windows|Linux|macOS]
   36: - Power Supply:         [USB|external 5V|external 3.3V|Battery]
   37: 
   38: ## Problem Description
   39: 
   40: //Detailed problem description goes here.
   41: 
   42: ### Expected Behavior
   43: 
   44: ### Actual Behavior
   45: 
   46: ### Steps to repropduce
   47: 
   48: 1. step1
   49: 2. ...
   50: 
   51: // It helps if you attach a picture of your setup/wiring here.
   52: 
   53: 
   54: ### Code to reproduce this issue
   55: 
   56: ```cpp
   57: // the code should be wrapped in the ```cpp tag so that it will be displayed better.
   58: #include "esp_log.h"
   59: 
   60: void app_main()
   61: {
   62:     
   63: }
   64: 
   65: ```
   66: // If your code is longer than 30 lines, [GIST](https://gist.github.com) is preferred.
   67: 
   68: ## Debug Logs
   69: 
   70: ```
   71: Debug log goes here, should contain the backtrace, as well as the reset source if it is a crash.
   72: Please copy the plain text here for us to search the error log. Or attach the complete logs but leave the main part here if the log is *too* long.
   73: ```
   74: 
   75: ## Other items if possible
   76: 
   77: - [ ] sdkconfig file (attach the sdkconfig file from your project folder)
   78: - [ ] elf file in the ``build`` folder (**note this may contain all the code details and symbols of your project.**)
   79: - [ ] coredump (This provides stacks of tasks.) 
   80: 
```

### `lib/esp-dsp/modules/common/include/dsp_common.h` (2321 bytes, 90 lines)
```cpp
    1: // Copyright 2018-2022 Espressif Systems (Shanghai) PTE LTD
    2: //
    3: // Licensed under the Apache License, Version 2.0 (the "License");
    4: // you may not use this file except in compliance with the License.
    5: // You may obtain a copy of the License at
    6: //
    7: //     http://www.apache.org/licenses/LICENSE-2.0
    8: //
    9: // Unless required by applicable law or agreed to in writing, software
   10: // distributed under the License is distributed on an "AS IS" BASIS,
   11: // WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   12: // See the License for the specific language governing permissions and
   13: // limitations under the License.
   14: 
   15: #ifndef _dsp_common_H_
   16: #define _dsp_common_H_
   17: #include <stdint.h>
   18: #include <stdbool.h>
   19: #include "dsp_err.h"
   20: #include "esp_idf_version.h"
   21: 
   22: #if defined(__XTENSA__) || defined(__riscv)
   23: #if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(4, 4, 0)
   24: #include "esp_cpu.h"
   25: #else
   26: #include "soc/cpu.h"
   27: #endif
   28: #endif
   29: 
   30: #ifdef __cplusplus
   31: extern "C"
   32: {
   33: #endif
   34: 
   35: /**
   36:  * @brief      check power of two
   37:  * The function check if the argument is power of 2.
   38:  * The implementation use ANSI C and could be compiled and run on any platform
   39:  *
   40:  * @return
   41:  *      - true if x is power of two
   42:  *      - false if no
   43:  */
   44: bool dsp_is_power_of_two(int x);
   45: 
   46: 
   47: /**
   48:  * @brief      Power of two
   49:  * The function return power of 2 for values 2^N.
   50:  * The implementation use ANSI C and could be compiled and run on any platform
   51:  *
   52:  * @return
   53:  *      - power of two
   54:  */
   55: int dsp_power_of_two(int x);
   56: 
   57: 
   58: /**
   59:  * @brief   Logginng for esp32s3 TIE core
   60:  * Registers covered q0 to q7, ACCX and SAR_BYTE
   61:  *
   62:  * @param n_regs: number of registers to be logged at once
   63:  * @param ...: register codes 0, 1, 2, 3, 4, 5, 6, 7, 'a', 's'
   64:  *
   65:  * @return ESP_OK
   66:  *
   67:  */
   68: esp_err_t tie_log(int n_regs, ...);
   69: 
   70: #ifdef __cplusplus
   71: }
   72: #endif
   73: 
   74: // esp_cpu_get_ccount function is implemented in IDF 4.1 and later
   75: #if defined(__XTENSA__) || defined(__riscv)
   76: #if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
   77: #define dsp_get_cpu_cycle_count  esp_cpu_get_cycle_count
   78: #else
   79: #if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(4, 1, 0)
   80: #define dsp_get_cpu_cycle_count  esp_cpu_get_ccount
   81: #else
   82: #define dsp_get_cpu_cycle_count  xthal_get_ccount
   83: #endif
   84: #endif // ESP_IDF_VERSION
   85: #else
   86: // Linux Target
   87: #include <x86intrin.h>
   88: #define dsp_get_cpu_cycle_count  __rdtsc
   89: #endif
   90: #endif // _dsp_common_H_
```

### `lib/esp-dsp/modules/common/include/dsp_err.h` (752 bytes, 23 lines)
```cpp
    1: // Copyright 2018-2019 Espressif Systems (Shanghai) PTE LTD
    2: //
    3: // Licensed under the Apache License, Version 2.0 (the "License");
    4: // you may not use this file except in compliance with the License.
    5: // You may obtain a copy of the License at
    6: //
    7: //     http://www.apache.org/licenses/LICENSE-2.0
    8: //
    9: // Unless required by applicable law or agreed to in writing, software
   10: // distributed under the License is distributed on an "AS IS" BASIS,
   11: // WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   12: // See the License for the specific language governing permissions and
   13: // limitations under the License.
   14: 
   15: 
   16: #ifndef _DSP_ERR_H_
   17: #define _DSP_ERR_H_
   18: 
   19: #include "stdint.h"
   20: #include "esp_err.h"
   21: #include "dsp_err_codes.h"
   22: 
   23: #endif // _DSP_ERR_H_
```

