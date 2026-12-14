# Paired analysis: data-quality report

Campaigns: results/campaign_S1_FailRun, results/campaign_S2_multi_drone_failure, results/campaign_S3_v2, results/campaign_S4_v2  
Reference method: `decentralized`; baseline scope: `common`; oracle solve time discounted: True; sigma holds final utilization: True; Holm family: metric

## Runs by state

| Scenario | N | Method | State | Runs |
|---|---|---|---|---|
| S1 | 2 | cbba | done | 11 |
| S1 | 2 | centralized | done | 11 |
| S1 | 2 | decentralized | done | 11 |
| S1 | 2 | norecovery | done | 10 |
| S1 | 2 | oracle | done | 11 |
| S1 | 3 | cbba | done | 11 |
| S1 | 3 | centralized | done | 11 |
| S1 | 3 | decentralized | done | 11 |
| S1 | 3 | norecovery | done | 10 |
| S1 | 3 | oracle | done | 11 |
| S1 | 4 | cbba | done | 11 |
| S1 | 4 | centralized | done | 11 |
| S1 | 4 | decentralized | done | 11 |
| S1 | 4 | norecovery | done | 10 |
| S1 | 4 | oracle | done | 11 |
| S1 | 5 | cbba | done | 11 |
| S1 | 5 | centralized | done | 11 |
| S1 | 5 | decentralized | done | 11 |
| S1 | 5 | norecovery | done | 10 |
| S1 | 5 | oracle | done | 11 |
| S2 | 3 | cbba | done | 10 |
| S2 | 3 | centralized | done | 10 |
| S2 | 3 | decentralized | done | 10 |
| S2 | 3 | norecovery | done | 10 |
| S2 | 3 | oracle | done | 10 |
| S2 | 4 | cbba | done | 10 |
| S2 | 4 | centralized | done | 10 |
| S2 | 4 | decentralized | done | 10 |
| S2 | 4 | norecovery | done | 10 |
| S2 | 4 | oracle | done | 10 |
| S2 | 5 | cbba | done | 10 |
| S2 | 5 | centralized | done | 10 |
| S2 | 5 | decentralized | done | 10 |
| S2 | 5 | norecovery | done | 10 |
| S2 | 5 | oracle | done | 10 |
| S3 | 2 | cbba | done | 10 |
| S3 | 2 | centralized | done | 10 |
| S3 | 2 | decentralized | done | 10 |
| S3 | 2 | oracle | done | 10 |
| S3 | 3 | cbba | done | 10 |
| S3 | 3 | centralized | done | 10 |
| S3 | 3 | decentralized | done | 10 |
| S3 | 3 | oracle | done | 10 |
| S3 | 4 | cbba | done | 10 |
| S3 | 4 | centralized | done | 10 |
| S3 | 4 | decentralized | done | 10 |
| S3 | 4 | oracle | done | 10 |
| S3 | 5 | cbba | done | 10 |
| S3 | 5 | centralized | done | 10 |
| S3 | 5 | decentralized | done | 10 |
| S3 | 5 | oracle | done | 10 |
| S4 | 2 | cbba | done | 10 |
| S4 | 2 | centralized | done | 10 |
| S4 | 2 | decentralized | done | 10 |
| S4 | 2 | oracle | done | 10 |
| S4 | 3 | cbba | done | 10 |
| S4 | 3 | centralized | done | 10 |
| S4 | 3 | decentralized | done | 10 |
| S4 | 3 | oracle | done | 10 |
| S4 | 4 | cbba | done | 10 |
| S4 | 4 | centralized | done | 10 |
| S4 | 4 | decentralized | done | 10 |
| S4 | 4 | oracle | done | 10 |
| S4 | 5 | cbba | done | 10 |
| S4 | 5 | centralized | done | 10 |
| S4 | 5 | decentralized | done | 10 |
| S4 | 5 | oracle | done | 10 |

## Usable runs per cell

| Scenario | N | Auction | Hybrid | CBBA | Oracle | No recovery | No lock |
|---|---|---|---|---|---|---|---|
| S1 | 2 | 10 | 10 | 10 | 10 | 10 | 0 |
| S1 | 3 | 10 | 10 | 10 | 10 | 10 | 0 |
| S1 | 4 | 10 | 10 | 10 | 10 | 10 | 0 |
| S1 | 5 | 10 | 10 | 10 | 10 | 10 | 0 |
| S2 | 3 | 10 | 10 | 10 | 10 | 0 | 0 |
| S2 | 4 | 10 | 10 | 10 | 10 | 0 | 0 |
| S2 | 5 | 10 | 10 | 9 | 10 | 0 | 0 |
| S3 | 2 | 10 | 10 | 10 | 10 | 0 | 0 |
| S3 | 3 | 10 | 10 | 10 | 10 | 0 | 0 |
| S3 | 4 | 10 | 10 | 10 | 10 | 0 | 0 |
| S3 | 5 | 10 | 10 | 10 | 10 | 0 | 0 |
| S4 | 2 | 10 | 10 | 10 | 10 | 0 | 0 |
| S4 | 3 | 10 | 10 | 10 | 10 | 0 | 0 |
| S4 | 4 | 10 | 10 | 10 | 10 | 0 | 0 |
| S4 | 5 | 10 | 10 | 10 | 10 | 0 | 0 |

## Missing pairs

- S2 N=5 vs cbba: Auction only: [4]; CBBA only: []

## Failed or unusable runs

- `multi_drone_failure_multi_drone_failure_count3_norecovery_r1`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count3_norecovery_r10`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count3_norecovery_r2`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count3_norecovery_r3`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count3_norecovery_r4`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count3_norecovery_r5`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count3_norecovery_r6`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count3_norecovery_r7`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count3_norecovery_r8`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count3_norecovery_r9`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count4_norecovery_r1`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count4_norecovery_r10`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count4_norecovery_r2`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count4_norecovery_r3`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count4_norecovery_r4`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count4_norecovery_r5`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count4_norecovery_r6`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count4_norecovery_r7`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count4_norecovery_r8`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count4_norecovery_r9`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count5_cbba_r4`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count5_norecovery_r1`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count5_norecovery_r10`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count5_norecovery_r2`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count5_norecovery_r3`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count5_norecovery_r4`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count5_norecovery_r5`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count5_norecovery_r6`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count5_norecovery_r7`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count5_norecovery_r8`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)
- `multi_drone_failure_multi_drone_failure_count5_norecovery_r9`: 2 failures scheduled, only 1 injected (the run does not follow its schedule)

## Schedule mismatches (pair dropped)

None.

## Duplicate (cell, method, rep)

None.

## Makespan outliers

- `FailRun_FailRun_count4_cbba_r4`: makespan 175.1 s, robust z = +6.7 (cell median 145.6 s)
- `FailRun_FailRun_count5_centralized_r1`: makespan 154.3 s, robust z = +9.3 (cell median 136.4 s)
- `FailRun_FailRun_count5_centralized_r4`: makespan 146.1 s, robust z = +5.0 (cell median 136.4 s)
- `multi_drone_failure_multi_drone_failure_count4_cbba_r5`: makespan 158.4 s, robust z = -3.9 (cell median 189.0 s)
- `multi_drone_failure_multi_drone_failure_count5_cbba_r2`: makespan 120.6 s, robust z = -5.5 (cell median 154.9 s)
- `multi_drone_failure_multi_drone_failure_count5_cbba_r7`: makespan 181.1 s, robust z = +4.2 (cell median 154.9 s)
- `multi_drone_failure_multi_drone_failure_count5_oracle_r5`: makespan 225.0 s, robust z = +3.5 (cell median 134.3 s)
- `multi_drone_failure_multi_drone_failure_count5_oracle_r8`: makespan 227.3 s, robust z = +3.6 (cell median 134.3 s)
- `multi_panel_failure_runs_multi_panel_failure_runs_count3_decentralized_r8`: makespan 166.4 s, robust z = +6.7 (cell median 147.1 s)
- `multi_panel_failure_runs_multi_panel_failure_runs_count5_decentralized_r8`: makespan 108.4 s, robust z = +4.2 (cell median 94.5 s)
- `multi_panel_drone_failure_multi_panel_drone_failure_count5_decentralized_r9`: makespan 170.3 s, robust z = +11.5 (cell median 112.5 s)
- `multi_panel_drone_failure_multi_panel_drone_failure_count5_oracle_r5`: makespan 131.9 s, robust z = +5.1 (cell median 113.0 s)

## Incomplete coverage

None.

## Communication not recorded

None.

## Oracle solve time missing

None.

## Scheduled events not seen in bag

None.

## Re-inspections not re-visited

- `multi_panel_drone_failure_multi_panel_drone_failure_count5_decentralized_r9`: wp_12: anomaly at 48.76 s, re-visit not found

## Runs ending after the sigma_H horizon

None.

## Re-inspections excluded from T_reinsp (reason given)

None.

## Nominal baselines used (rho, sigma)

| Scenario | N | Method | Baseline of | T_nom (s) | AUC_nom | Source |
|---|---|---|---|---|---|---|
| S1 | 2 | cbba->decentralized | decentralized | 171.1 | 79.7 | campaign (1 runs) |
| S1 | 2 | centralized->decentralized | decentralized | 171.1 | 79.7 | campaign (1 runs) |
| S1 | 2 | decentralized | decentralized | 171.1 | 79.7 | campaign (1 runs) |
| S1 | 2 | norecovery | decentralized | 171.1 | 79.7 | campaign (1 runs) |
| S1 | 2 | oracle | decentralized | 171.1 | 79.7 | campaign (1 runs) |
| S1 | 3 | cbba->decentralized | decentralized | 144.1 | 75.9 | campaign (1 runs) |
| S1 | 3 | centralized->decentralized | decentralized | 144.1 | 75.9 | campaign (1 runs) |
| S1 | 3 | decentralized | decentralized | 144.1 | 75.9 | campaign (1 runs) |
| S1 | 3 | norecovery | decentralized | 144.1 | 75.9 | campaign (1 runs) |
| S1 | 3 | oracle | decentralized | 144.1 | 75.9 | campaign (1 runs) |
| S1 | 4 | cbba->decentralized | decentralized | 110.7 | 55.6 | campaign (1 runs) |
| S1 | 4 | centralized->decentralized | decentralized | 110.7 | 55.6 | campaign (1 runs) |
| S1 | 4 | decentralized | decentralized | 110.7 | 55.6 | campaign (1 runs) |
| S1 | 4 | norecovery | decentralized | 110.7 | 55.6 | campaign (1 runs) |
| S1 | 4 | oracle | decentralized | 110.7 | 55.6 | campaign (1 runs) |
| S1 | 5 | cbba->decentralized | decentralized | 79.4 | 32.7 | campaign (1 runs) |
| S1 | 5 | centralized->decentralized | decentralized | 79.4 | 32.7 | campaign (1 runs) |
| S1 | 5 | decentralized | decentralized | 79.4 | 32.7 | campaign (1 runs) |
| S1 | 5 | norecovery | decentralized | 79.4 | 32.7 | campaign (1 runs) |
| S1 | 5 | oracle | decentralized | 79.4 | 32.7 | campaign (1 runs) |
| S2 | 3 | cbba->decentralized | decentralized | 144.1 | 75.9 | campaign (1 runs) |
| S2 | 3 | centralized->decentralized | decentralized | 144.1 | 75.9 | campaign (1 runs) |
| S2 | 3 | decentralized | decentralized | 144.1 | 75.9 | campaign (1 runs) |
| S2 | 3 | oracle | decentralized | 144.1 | 75.9 | campaign (1 runs) |
| S2 | 4 | cbba->decentralized | decentralized | 110.7 | 55.6 | campaign (1 runs) |
| S2 | 4 | centralized->decentralized | decentralized | 110.7 | 55.6 | campaign (1 runs) |
| S2 | 4 | decentralized | decentralized | 110.7 | 55.6 | campaign (1 runs) |
| S2 | 4 | oracle | decentralized | 110.7 | 55.6 | campaign (1 runs) |
| S2 | 5 | cbba->decentralized | decentralized | 79.4 | 32.7 | campaign (1 runs) |
| S2 | 5 | centralized->decentralized | decentralized | 79.4 | 32.7 | campaign (1 runs) |
| S2 | 5 | decentralized | decentralized | 79.4 | 32.7 | campaign (1 runs) |
| S2 | 5 | oracle | decentralized | 79.4 | 32.7 | campaign (1 runs) |
| S3 | 2 | cbba->decentralized | decentralized | 171.1 | 79.7 | campaign (1 runs) |
| S3 | 2 | centralized->decentralized | decentralized | 171.1 | 79.7 | campaign (1 runs) |
| S3 | 2 | decentralized | decentralized | 171.1 | 79.7 | campaign (1 runs) |
| S3 | 2 | oracle | decentralized | 171.1 | 79.7 | campaign (1 runs) |
| S3 | 3 | cbba->decentralized | decentralized | 144.1 | 75.9 | campaign (1 runs) |
| S3 | 3 | centralized->decentralized | decentralized | 144.1 | 75.9 | campaign (1 runs) |
| S3 | 3 | decentralized | decentralized | 144.1 | 75.9 | campaign (1 runs) |
| S3 | 3 | oracle | decentralized | 144.1 | 75.9 | campaign (1 runs) |
| S3 | 4 | cbba->decentralized | decentralized | 110.7 | 55.6 | campaign (1 runs) |
| S3 | 4 | centralized->decentralized | decentralized | 110.7 | 55.6 | campaign (1 runs) |
| S3 | 4 | decentralized | decentralized | 110.7 | 55.6 | campaign (1 runs) |
| S3 | 4 | oracle | decentralized | 110.7 | 55.6 | campaign (1 runs) |
| S3 | 5 | cbba->decentralized | decentralized | 79.4 | 32.7 | campaign (1 runs) |
| S3 | 5 | centralized->decentralized | decentralized | 79.4 | 32.7 | campaign (1 runs) |
| S3 | 5 | decentralized | decentralized | 79.4 | 32.7 | campaign (1 runs) |
| S3 | 5 | oracle | decentralized | 79.4 | 32.7 | campaign (1 runs) |
| S4 | 2 | cbba->decentralized | decentralized | 171.1 | 79.7 | campaign (1 runs) |
| S4 | 2 | centralized->decentralized | decentralized | 171.1 | 79.7 | campaign (1 runs) |
| S4 | 2 | decentralized | decentralized | 171.1 | 79.7 | campaign (1 runs) |
| S4 | 2 | oracle | decentralized | 171.1 | 79.7 | campaign (1 runs) |
| S4 | 3 | cbba->decentralized | decentralized | 144.1 | 75.9 | campaign (1 runs) |
| S4 | 3 | centralized->decentralized | decentralized | 144.1 | 75.9 | campaign (1 runs) |
| S4 | 3 | decentralized | decentralized | 144.1 | 75.9 | campaign (1 runs) |
| S4 | 3 | oracle | decentralized | 144.1 | 75.9 | campaign (1 runs) |
| S4 | 4 | cbba->decentralized | decentralized | 110.7 | 55.6 | campaign (1 runs) |
| S4 | 4 | centralized->decentralized | decentralized | 110.7 | 55.6 | campaign (1 runs) |
| S4 | 4 | decentralized | decentralized | 110.7 | 55.6 | campaign (1 runs) |
| S4 | 4 | oracle | decentralized | 110.7 | 55.6 | campaign (1 runs) |
| S4 | 5 | cbba->decentralized | decentralized | 79.4 | 32.7 | campaign (1 runs) |
| S4 | 5 | centralized->decentralized | decentralized | 79.4 | 32.7 | campaign (1 runs) |
| S4 | 5 | decentralized | decentralized | 79.4 | 32.7 | campaign (1 runs) |
| S4 | 5 | oracle | decentralized | 79.4 | 32.7 | campaign (1 runs) |

No baseline (rho, sigma undefined): S1 N=2 norecovery, S1 N=3 norecovery, S1 N=4 norecovery, S1 N=5 norecovery
