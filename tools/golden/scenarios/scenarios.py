"""正解データのシナリオ。入力はデータの置き場所からの相対パス(ヘッダーに残るため)。
conf に書いた行の後ろに set の行を足して使う(同じ項目は後の行が有効)。"""
O = 'igs/{}_R_20262170000_01D_30S_MO.rnx'
NAV = 'igs/BRDC00IGS_R_20262170000_01D_MN.rnx'
D26, H6 = '2026/08/05', ('2026/08/05', '06:00:00')
L6 = ['malib/PRN204L6QZS_20260805000000.l6', 'malib/PRN201L6QZS_20260805000000.l6']
TID, STR1, STR2, MIZU = (O.format(s) for s in ('TID100AUS', 'STR100AUS', 'STR200AUS', 'MIZU00JPN'))
S24 = ['malib/MALIB_OSS_data_obsnav_240822-1100.obs', 'malib/MALIB_OSS_data_obsnav_240822-1100.nav', 'malib/2024235L.209.l6']
RK, RS = 'rtk_kinematic_str1.conf', 'rtk_static_str1.conf'

def s(name, conf, inputs, te, set=(), args=(), ts=None, group='rtk'):
    return dict(name=name, conf=conf, inputs=inputs, te=te, ts=ts, set=list(set), args=list(args), group=group)

SCENARIOS = [
    # RTK、DGPS、移動基線(6時間、30秒値)
    s('rtk-tid1-str1', RK, [TID, STR1, NAV], H6),
    s('rtk-str2-str1', RK, [STR2, STR1, NAV], H6),
    s('rtk-tkbg-tskb', 'rtk_kinematic_tskb.conf', [O.format('TKBG00JPN'), O.format('TSKB00JPN'), NAV], H6),
    s('rtk-dae2-daej', 'rtk_kinematic_daej.conf', [O.format('DAE200KOR'), O.format('DAEJ00KOR'), NAV], H6),
    s('rtk-1hz-str2-str1', RK, ['igs/STR2_1HZ_01H.rnx', 'igs/STR1_1HZ_01H.rnx', NAV], (D26, '01:00:00')),
    s('static-tid1-str1', RS, [TID, STR1, NAV], H6),
    s('movingbase-str2-str1', 'movingbase.conf', [STR2, STR1, NAV], H6),
    s('dgps-tid1-str1', 'dgps_str1.conf', [TID, STR1, NAV], H6, group='code'),
    # RTKの設定違い
    s('rtk-allsys', RK, [TID, STR1, NAV], H6, ['pos1-navsys=61', 'pos1-frequency=l1+2+3', 'pos2-gloarmode=on', 'pos2-bdsarmode=on', 'pos2-ign_chierr=on']),
    s('rtk-instantaneous', RK, [STR2, STR1, NAV], H6, ['pos2-armode=instantaneous']),
    s('rtk-fixhold', RK, [TID, STR1, NAV], H6, ['pos2-armode=fix-and-hold']),
    # 30秒値のdynamicsは、MALIBでは共分散が壊れて座標が固まるため、1秒値で比べる(README参照)
    s('rtk-dynamics', RK, ['igs/STR2_1HZ_01H.rnx', 'igs/STR1_1HZ_01H.rnx', NAV], (D26, '01:00:00'), ['pos1-dynamics=dynamics']),
    s('rtk-estiono', RK, [TID, STR1, NAV], H6, ['pos1-ionoopt=est-stec', 'pos1-tropopt=est-ztd']),
    s('rtk-backward', RK, [TID, STR1, NAV], H6, ['pos1-soltype=backward']),
    s('rtk-combined', RK, [TID, STR1, NAV], H6, ['pos1-soltype=combined']),
    s('fixed-tid1-str1', RK, [TID, STR1, NAV], H6, ['pos1-posmode=fixed', 'ant1-postype=xyz', 'ant1-pos1=-4460996.0', 'ant1-pos2=2682557.1', 'ant1-pos3=-3674444.0'], group='state'),
    # 単独測位と入力形式
    s('single-tid1', RK, [TID, NAV], H6, ['pos1-posmode=single', 'pos1-navsys=61', 'out-outvel=on'], group='code'),
    s('single-rinex2-gode', RK, ['igs/gode2170.26o', NAV], H6, ['pos1-posmode=single'], group='code'),
    s('single-rinex4-dae2', RK, [O.format('DAE200KOR'), 'igs/BRD400DLR_S_20262170000_01D_MN.rnx'], H6, ['pos1-posmode=single'], group='code'),
    # 出力の書式
    *[s(f'format-{n}', RK, [TID, STR1, NAV], (D26, '00:30:00'), v, group='format') for n, v in {
        'xyz': ['out-solformat=xyz', 'out-outvel=on', 'pos1-dynamics=dynamics'], 'enu': ['out-solformat=enu', 'out-timeform=tow'],
        'nmea': ['out-solformat=nmea'], 'dms-utc': ['out-degform=dms', 'out-timesys=utc', 'out-timendec=1', 'out-height=geodetic'],
        'comma': ['out-fieldsep=,', 'out-timesys=jst', 'out-outopt=on']}.items()],
    # PPP、PPP-AR
    s('ppp-ar-sample', 'rnx2rtkp_sample.conf', S24, ('2024/08/22', '12:10:00'), group='ppp-long'),
    s('ppp-ar-sample-10min', 'rnx2rtkp_sample.conf', S24, ('2024/08/22', '11:10:00'), args=['-opkf', '1'], group='ppp'),
    s('ppp-ar-mizu', 'pppar_mizu.conf', [MIZU, NAV, *L6], (D26, '02:00:00'), args=['-opkf', '1'], group='ppp'),
    s('ppp-float-mizu', 'pppar_mizu.conf', [MIZU, NAV, *L6], (D26, '02:00:00'), ['pos2-armode=off'], group='ppp'),
    s('ppp-static-mizu', 'pppar_mizu.conf', [MIZU, NAV, *L6], (D26, '02:00:00'), ['pos1-posmode=ppp-static'], group='ppp'),
    s('ppp-dualfreq-mizu', 'pppar_mizu.conf', [MIZU, NAV, *L6], (D26, '02:00:00'), ['pos1-ionoopt=dual-freq', 'pos1-frequency=l1+2', 'pos2-armode=off'], group='ppp'),
    # 上のシナリオは、広域電離層補正を別の状態に当てるMALIBの不具合を踏んでいる(README参照)
    s('ppp-dualfreq-noionocorr-mizu', 'pppar_mizu.conf', [MIZU, NAV, *L6], (D26, '02:00:00'), ['pos1-ionoopt=dual-freq', 'pos1-frequency=l1+2', 'pos2-armode=off', 'pos2-ionocorr=off'], group='ppp-option'),
    # PPPの設定違い
    s('ppp-dynamics-mizu', 'pppar_mizu.conf', [MIZU, NAV, *L6], (D26, '01:00:00'), ['pos1-dynamics=dynamics'], group='ppp-option'),
    s('ppp-fixed-mizu', 'pppar_mizu.conf', [MIZU, NAV, *L6], (D26, '00:30:00'), ['pos1-posmode=ppp-fixed', 'ant1-postype=xyz', 'ant1-pos1=-3857171.43', 'ant1-pos2=3108692.75', 'ant1-pos3=4004040.15'], group='ppp-option'),
    s('ppp-car-instantaneous-mizu', 'pppar_mizu.conf', [MIZU, NAV, *L6], (D26, '00:40:00'), ['pos2-car=on', 'pos2-armode=instantaneous'], group='ppp-option'),
    s('ppp-sub-brdc-mizu', 'pppar_mizu.conf', [MIZU, NAV], (D26, '00:40:00'), ['pos1-subopt=brdc', 'pos2-uncorrbias=0', 'pos1-exclsats='], group='ppp-option'),
    s('ppp-sub-rt-mizu', 'pppar_mizu.conf', [MIZU, NAV], (D26, '00:40:00'), ['pos1-subopt=rt'], args=['-subssr', L6[0]], group='ppp-option'),
    # 相対測位の設定違い
    *[s(n, RK, [TID, STR1, NAV], (D26, '01:00:00'), v, group='rtk-option') for n, v in {
        'rtk-ionofree': ['pos1-ionoopt=dual-freq'],
        'rtk-ztdgrad-tide': ['pos1-ionoopt=est-stec', 'pos1-tropopt=est-ztdgrad', 'pos1-tidecorr=on'],
        'rtk-antenna': ['pos1-navsys=1', 'pos1-posopt2=on', 'ant1-anttype=*', 'ant2-anttype=*', 'file-rcvantfile=malib/igs20_2423.atx'],
        'rtk-base-single': ['ant2-postype=single'],
        'rtk-base-rinexhead': ['ant2-postype=rinexhead'],
        'static-combined-single': ['pos1-posmode=static', 'pos1-soltype=combined', 'out-solstatic=single'],
        'static-backward-single': ['pos1-posmode=static', 'pos1-soltype=backward', 'out-solstatic=single'],
        'dgps-combined': ['pos1-posmode=dgps', 'pos1-soltype=combined']}.items()],
    # ローバーは1秒値、基準局は30秒値
    *[s(n, RK, ['igs/STR2_1HZ_01H.rnx', STR1, NAV], (D26, '00:20:00'), v, group='rtk-option') for n, v in {
        'rtk-age': [], 'rtk-interp': ['misc-timeinterp=on'],
        'rtk-interp-backward': ['misc-timeinterp=on', 'pos1-soltype=backward']}.items()],
    s('rtk-dynamics-combined', RK, ['igs/STR2_1HZ_01H.rnx', 'igs/STR1_1HZ_01H.rnx', NAV], (D26, '00:10:00'), ['pos1-dynamics=dynamics', 'pos1-soltype=combined', 'out-outvel=on'], group='rtk-option'),
    s('movingbase-length', 'movingbase.conf', [STR2, STR1, NAV], (D26, '01:00:00'), ['pos2-baselen=70.0', 'pos2-basesig=0.01'], group='rtk-option'),
    *[s(f'ppp-{n}-brdc-mizu', 'pppar_mizu.conf', [MIZU, NAV], (D26, '00:40:00'), ['pos1-subopt=brdc', 'pos2-uncorrbias=0', 'pos1-exclsats=', f'pos1-soltype={n}'], group='ppp-direction')
      for n in ('backward', 'combined')],
]
