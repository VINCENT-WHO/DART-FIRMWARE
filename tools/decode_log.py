"""Export .DLG IMU/frame/synchronization records. Video is the paired .AVI."""
from pathlib import Path
import argparse,csv,json,struct,re
from wire import records,signed_delta
IMU=struct.Struct('<III6hHHI')
ROLL=struct.Struct('<4Ii4h13HbBHBB')  # common/roll_log.h, v1
GUIDE=struct.Struct('<I4i3hH4B')      # common/guide_log.h, v1
ROLL_MODES=('off','roll','guide','center','invalid','handover')
GUIDE_AB_STATES=('uninit','init1','running','frozen')
CSV_FIELDS={
    'imu.csv': ('sequence','time_from_trigger_s','f1_time_us','h7_rx_us','h7_estimated_sample_us',
        'gyro_x_dps','gyro_y_dps','gyro_z_dps','acc_x_g','acc_y_g','acc_z_g',
        'accel_sensor_time_24bit','flags','gyro_valid','accel_valid','gyro_fresh','accel_fresh',
        'spi_error','late','missed_ticks'),
    'frames.csv': ('index','h7_frame_end_us','jpeg_bytes','camera_completed_counter'),
    'clock_sync.csv': ('h7_sent_us','f1_us','h7_received_us','rtt_us'),
    'roll.csv': ('sequence','sample_us','pwm_start_us','launch_us','time_from_launch_s','h7_rx_us',
        'mode','imu_flags','imu_match','bias_valid','latch_uncertain','pulse_clipped','period_gap',
        'roll_deg','rate_filtered_dps','acc_filtered_dps2','bias_raw','bias_dps','roll_cmd_us',
        'pwm1_us','pwm2_us','pwm3_us','pwm4_us','neutral1_us','neutral2_us','neutral3_us','neutral4_us',
        'common_us','angle_kp','rate_kp','rate_kd','limit_us','acc_limit_dps2','sign'),
    'guide.csv': ('h7_frame_end_us','capture_s','dt_ms','ab_state','found','active','release',
        'pn_mode','frozen','rejected','att_valid','head_right_deg','lam_meas_deg','lam_hat_deg',
        'lam_dot_hat_dps','ay_cmd_mps2','pitch_w_ref_dps','yaw_w_ref_dps'),
}
FINAL_EVENT=re.compile(r'FINAL failed=([0-9]+)(?: [A-Za-z_][A-Za-z0-9_]*=[^ ]+)*')

def roll_rows(samples, imu):
    """Use the PWM update clock, not UART arrival time or the next IMU sample."""
    sources={(v[0],v[1]):v[9] for _,v in imu}
    previous=None
    for received, values in samples:
        seq,t,edge,launch,angle,rate,acc,bias,cmd,*tail=values
        pwm,neutral=tail[:4],tail[4:8]
        kp,kw,ka,limit,amax,sign,mode,flags,version,status=tail[8:]
        gap=previous is not None and not 19000 <= signed_delta(edge,previous) <= 21000
        previous=edge
        # Cross-boundary writes may have latched mixed channels. Never report those as measured input.
        common=None if status&1 else (sum(pwm)-sum(neutral))/4
        row=dict(sequence=seq,sample_us=t,pwm_start_us=edge,launch_us=launch,
                 time_from_launch_s=signed_delta(edge,launch)/1e6,h7_rx_us=received,
                 mode=ROLL_MODES[mode],imu_flags=flags,imu_match=sources.get((seq,t))==flags,
                 bias_valid=bool(status&2),latch_uncertain=bool(status&1),pulse_clipped=bool(status&4),
                 period_gap=gap,roll_deg=angle/1e6,rate_filtered_dps=rate/10,acc_filtered_dps2=acc/10,
                 bias_raw=bias,bias_dps=bias*2000/32768,roll_cmd_us=cmd,common_us=common,
                 angle_kp=kp/256,rate_kp=kw/16,rate_kd=ka/256,limit_us=limit,acc_limit_dps2=amax/10,sign=sign)
        for i in range(4):
            row[f'pwm{i+1}_us']=pwm[i]
            row[f'neutral{i+1}_us']=neutral[i]
        yield row

def guide_rows(samples):
    for frame_end_us, values in samples:
        cap_us,head,lam_m,lam_h,lam_d,ay_mm,pw10,yw10,dt10,ab_st,flags,ver,_res=values
        yield dict(
            h7_frame_end_us=frame_end_us,
            capture_s=cap_us/1e6,
            dt_ms=dt10/100,
            ab_state=GUIDE_AB_STATES[ab_st],
            found=bool(flags&1),
            active=bool(flags&2),
            release=bool(flags&4),
            pn_mode=bool(flags&8),
            frozen=bool(flags&16),
            rejected=bool(flags&32),
            att_valid=bool(flags&64),
            head_right_deg=head/1000,
            lam_meas_deg=lam_m/1000,
            lam_hat_deg=lam_h/1000,
            lam_dot_hat_dps=lam_d/1000,
            ay_cmd_mps2=ay_mm/1000,
            pitch_w_ref_dps=pw10/10,
            yaw_w_ref_dps=yw10/10,
        )

def decode_file(path,out):
    path=Path(path);out=Path(out);out.mkdir(parents=True,exist_ok=True)
    packets,errors,truncated=records(path.read_bytes())
    sync=[];imu=[];frames=[];events=[];roll=[];guide=[]
    for kind,seq,p in packets:
        if len(p)<4:errors+=1;continue
        received=struct.unpack_from('<I',p)[0];payload=p[4:]
        if kind==18 and len(payload)==12:
            sent,source,arrived=struct.unpack('<III',payload);rtt=(arrived-sent)%2**32
            sync.append({'h7_sent_us':sent,'f1_us':source,'h7_received_us':arrived,'rtt_us':rtt})
        elif kind==16 and len(payload)==32:
            values=IMU.unpack(payload);imu.append((received,values))
        elif kind==17 and len(payload)==12:
            i,n,sensor=struct.unpack('<III',payload);frames.append({'index':i,'h7_frame_end_us':received,'jpeg_bytes':n,'camera_completed_counter':sensor})
        elif kind==19:events.append({'h7_us':received,'text':payload.decode('ascii','replace')})
        elif kind==20 and len(payload)==ROLL.size:
            values=ROLL.unpack(payload)
            if values[-2]!=1 or values[-4]>=len(ROLL_MODES):
                errors+=1
            else:
                roll.append((received,values))
        elif kind==21 and len(payload)==GUIDE.size:
            values=GUIDE.unpack(payload)
            if values[-2]!=1 or values[-4]>=len(GUIDE_AB_STATES):
                errors+=1
            else:
                guide.append((received,values))
        else:errors+=1
    best=min(sync,key=lambda s:s['rtt_us']) if sync else None
    # 新固件使用触发样本为时间零点；兼容旧版没有TRIGGER事件的文件。
    trigger=None
    for event in events:
        match=re.search(r'TRIGGER f1_us=(\d+) h7_us=(\d+)',event['text'])
        if match:trigger={'f1_us':int(match[1]),'h7_us':int(match[2])};break
    rows=[];gaps=0;previous=None
    for received,v in imu:
        seq,t,st,*rest=v;gx,gy,gz,ax,ay,az,flags,reserved,missed=rest
        if previous is not None:gaps+=(seq-previous-1)%2**32
        previous=seq
        mapped=(best['h7_sent_us']+best['rtt_us']/2+signed_delta(t,best['f1_us'])) if best else None
        relative=signed_delta(t,trigger['f1_us'])/1e6 if trigger else None
        rows.append({'sequence':seq,'time_from_trigger_s':relative,'f1_time_us':t,'h7_rx_us':received,'h7_estimated_sample_us':mapped,
          'gyro_x_dps':gx*2000/32768,'gyro_y_dps':gy*2000/32768,'gyro_z_dps':gz*2000/32768,
          'acc_x_g':ax*24/32768,'acc_y_g':ay*24/32768,'acc_z_g':az*24/32768,
          'accel_sensor_time_24bit':st,'flags':flags,'gyro_valid':bool(flags&1),'accel_valid':bool(flags&2),
          'gyro_fresh':bool(flags&8),'accel_fresh':bool(flags&4),'spi_error':bool(flags&16),'late':bool(flags&32),'missed_ticks':missed})
    control=list(roll_rows(roll,imu))
    guide_data=list(guide_rows(guide))
    for filename,data in [('imu.csv',rows),('frames.csv',frames),('clock_sync.csv',sync),
                          ('roll.csv',control),('guide.csv',guide_data)]:
        # Replace this tool's tables, including empty ones, when reusing an output directory.
        with (out/filename).open('w',newline='',encoding='utf-8-sig') as f:
            writer=csv.DictWriter(f,fieldnames=CSV_FIELDS[filename]);writer.writeheader();writer.writerows(data)
    final_failed=None
    for event in events:
        match=FINAL_EVENT.fullmatch(event['text'])
        if match:final_failed=int(match[1])
    complete=final_failed is not None
    summary={'source':str(path),'trigger':trigger,'imu_samples':len(rows),'video_frames_logged':len(frames),'crc_or_format_errors':errors,'session_closed_marker':complete,
             'roll_frames':len(control),'roll_period_gaps':sum(r['period_gap'] for r in control),
             'roll_unmatched_imu':sum(not r['imu_match'] for r in control),
             'roll_uncertain_latches':sum(r['latch_uncertain'] for r in control),
             'guide_frames':len(guide_data),
             'final_failed':final_failed,'truncated_tail':truncated,'imu_sequence_gaps':gaps,'sync_pairs':len(sync),'best_sync':best,'events':events,
             'timing_note':'Sync midpoint is an estimate; RTT/2 bounds transport asymmetry only. Frame timestamp is DMA/frame end, not exposure time.',
             'axes_note':'Raw sensor axes; board-to-airframe mounting rotation and calibration are not yet applied.'}
    (out/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
    return summary
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('log');p.add_argument('--out',default='decoded');a=p.parse_args()
    print(json.dumps(decode_file(a.log,a.out),ensure_ascii=False,indent=2))
