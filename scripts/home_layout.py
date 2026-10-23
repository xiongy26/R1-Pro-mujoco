"""Two bedrooms, study, living room, kitchen, two bathrooms and balcony, in metres."""
def build_layout(fixed):
    rooms = [
        {'id':'living','name':'客厅','bounds':[-3,4.4,-2.8,2.8],'visit':[-.65,.4,0],'use':'会客休闲、沙发收纳；东北角为四人餐区'},
        {'id':'kitchen','name':'厨房','bounds':[4.4,9.2,-4.2,2.8],'visit':[6,-.8,0],'use':'烹饪备餐的工作空间；餐具杯归位北墙置物推车'},
        {'id':'bath_a','name':'主卫','bounds':[9.2,13.6,-4.2,-.7],'visit':[10.1,-2.3,0],'use':'洗漱淋浴区；主卫漱口杯归位洗手台托盘'},
        {'id':'bath_b','name':'客卫','bounds':[9.2,13.6,-.7,2.8],'visit':[10.1,1.2,0],'use':'洗漱淋浴区；客卫漱口杯归位洗手台托盘'},
        {'id':'bed_a','name':'主卧','bounds':[-3,2.5,5,10.5],'visit':[-.25,6,0],'use':'睡眠与床头阅读；主卧水杯归位东墙斗柜托盘'},
        {'id':'bed_b','name':'次卧','bounds':[2.5,8,5,10.5],'visit':[5.25,6,0],'use':'睡眠与床头阅读；次卧水杯归位东墙斗柜托盘'},
        {'id':'bed_c','name':'书房','bounds':[8,13.6,5,10.5],'visit':[10.8,6,0],'use':'阅读办公、3D 打印与桌面整理；书房水杯归位门边条案'},
    ]
    rooms.append({'id':'balcony','name':'生活阳台','bounds':[-3,4.4,-4.2,-2.8],'visit':[1.45,-3.45,0],'use':'洗衣晾晒与绿植养护'})
    colors=['.74 .64 .50 1','.77 .78 .73 1','.73 .80 .81 1','.76 .82 .82 1','.70 .60 .48 1','.76 .65 .53 1','.72 .63 .52 1','.78 .82 .80 1']
    for room,color in zip(rooms,colors):
        x0,x1,y0,y1=room['bounds']
        fixed('room_floor_'+room['id'],'box',[(x0+x1)/2,(y0+y1)/2,.001],[(x1-x0)/2,(y1-y0)/2,.001],color,contype='0',conaffinity='0')
    fixed('hall_floor','box',[5.3,3.925,.002],[8.3,1.075,.002],'.87 .83 .74 1',contype='0',conaffinity='0')
    # 玄关在走廊西端：入户门开在西墙，进门右手是鞋柜，左手端景柜与挂衣钩。
    fixed('entry_door','box',[-3.05,3.925,.55],[.035,.55,.55],'.50 .38 .26 1')
    fixed('entry_door_jamb_s','box',[-3.05,3.325,.55],[.05,.025,.56],'.44 .33 .22 1',contype='0',conaffinity='0')
    fixed('entry_door_jamb_n','box',[-3.05,4.525,.55],[.05,.025,.56],'.44 .33 .22 1',contype='0',conaffinity='0')
    fixed('entry_door_header','box',[-3.05,3.925,1.125],[.05,.60,.025],'.44 .33 .22 1',contype='0',conaffinity='0')
    fixed('entry_door_handle','cylinder',[-3.012,3.66,.98],[.012,.05],'.25 .22 .18 1',euler='1.5707963 0 0',contype='0',conaffinity='0')
    fixed('hall_doormat','box',[-2.42,3.925,.004],[.30,.55,.004],'.50 .42 .34 1',contype='0',conaffinity='0')
    fixed('hall_shoe_cabinet','box',[-1.85,4.70,.35],[.55,.18,.25],'.58 .46 .32 1')
    fixed('hall_shoe_cabinet_top','box',[-1.85,4.70,.615],[.58,.20,.015],'.62 .50 .35 1')
    fixed('hall_shoe_cabinet_kick','box',[-1.85,4.70,.05],[.51,.15,.05],'.38 .30 .22 1')
    for dx in (-.37,0,.37):
        fixed(f'hall_shoe_door_{dx}','box',[-1.85+dx,4.516,.35],[.17,.004,.24],'.62 .50 .35 1',contype='0',conaffinity='0')
    fixed('hall_console','box',[-2.87,3.13,.425],[.12,.21,.325],'.58 .46 .32 1')
    fixed('hall_console_top','box',[-2.86,3.13,.765],[.13,.21,.015],'.62 .50 .35 1')
    fixed('hall_console_kick','box',[-2.87,3.13,.05],[.10,.17,.05],'.38 .30 .22 1')
    fixed('hall_console_vase','cylinder',[-2.87,3.13,.845],[.05,.065],'.70 .56 .40 1',contype='0',conaffinity='0')
    for hy in (2.98,3.13,3.28):
        fixed(f'hall_coat_hook_{hy}','cylinder',[-2.955,hy,1.02],[.012,.06],'.30 .25 .20 1',euler='0 1.5707963 0',contype='0',conaffinity='0')
    # 长条地毯从玄关铺进走廊，串起入户动线。
    fixed('hall_runner','box',[0.9,3.9,.004],[2.6,.70,.004],'.62 .56 .46 1',contype='0',conaffinity='0')
    # 餐区在客厅东北角：四人餐桌衔接厨房与客厅动线，椅子推进桌边不挡通道。
    fixed('dining_table_top','box',[2.45,.9,.75],[.78,.46,.025],'.62 .46 .30 1')
    for lx in (1.85,3.05):
        for ly in (.64,1.16):
            fixed(f'dining_table_leg_{lx}_{ly}','box',[lx,ly,.36],[.035,.035,.36],'.34 .29 .23 1')
    for ci,(cx,cy2) in enumerate(((2.15,1.18),(2.75,1.18),(2.15,.62),(2.75,.62))):
        fixed(f'dining_chair_{ci}_seat','box',[cx,cy2,.46],[.19,.19,.022],'.55 .40 .26 1')
        fixed(f'dining_chair_{ci}_back','box',[cx,cy2+(.20 if cy2>.9 else -.20),.72],[.19,.02,.26],'.55 .40 .26 1')
        for dx in (-.15,.15):
            fixed(f'dining_chair_{ci}_leg_{dx}','box',[cx+dx,cy2-(.02 if cy2>.9 else -.02),.21],[.022,.022,.21],'.38 .30 .22 1')
    # Cutaway wall height preserves the view; door openings have physical clearance.
    def wall(name,axis,coordinate,start,end,gaps=()):
        cursor=start
        for i,(lo,hi) in enumerate([*sorted(gaps),(end,end)]):
            if lo>cursor:
                pos=[coordinate,(cursor+lo)/2,.55] if axis=='x' else [(cursor+lo)/2,coordinate,.55]
                size=[.06,(lo-cursor)/2,.55] if axis=='x' else [(lo-cursor)/2,.06,.55]
                fixed('house_wall_'+name+'_'+str(i),'box',pos,size,'.90 .88 .82 1')
            cursor=hi
    # 西墙开入户门洞，与玄关门框/门扇呼应。
    wall('left','x',-3.05,-4.25,10.55,[(3.35,4.5)])
    wall('right','x',13.65,-4.25,10.55)
    wall('back','y',10.55,-3.05,13.65)
    # Entrance side is cut away for the dollhouse view.
    wall('living_hall','y',2.85,-3,13.6,[(3.05,4.25),(6.1,7.3)])
    wall('bedroom_hall','y',5,-3,13.6,[(-.95,.45),(4.55,5.95),(10.1,11.5)])
    wall('bedroom_ab','x',2.5,5,10.5)
    wall('bedroom_bc','x',8,5,10.5)
    # 厨房门 1.4m：与卧室/卫浴门同宽，给机器人持物穿越留扫掠余量。
    wall('kitchen','x',4.4,-4.2,2.85,[(.6,2.0)])
    wall('bathrooms','x',9.2,-4.2,2.85,[(-3,-1.6),(.5,1.9)])
    wall('bath_divider','y',-.7,9.2,13.6)
    wall('balcony_partition','y',-2.8,-3,4.4,[(-2.6,2.2)])
    wall('balcony_rail','y',-4.2,-3,4.4)
    wall('balcony_east','x',4.4,-4.2,-2.8)
    for idx,room in enumerate(rooms[4:6]):
        x0,x1,_,_=room['bounds'];x=(x0+x1)/2
        fixed(f'bed_{idx}_frame','box',[x,9.15,.24],[.94,.97,.20],'.48 .34 .24 1')
        for dx in (-.80,.80):
            for dy in (-.82,.82):
                fixed(f'bed_{idx}_foot_{dx}_{dy}','box',[x+dx,9.15+dy,.02],[.055,.055,.02],'.38 .28 .20 1')
        fixed(f'bed_{idx}_mattress','box',[x,9.15,.54],[.90,.96,.10],'.88 .87 .81 1')
        fixed(f'bed_{idx}_headboard','box',[x,10.18,.63],[.96,.06,.43],'.55 .44 .33 1')
        fixed(f'bed_{idx}_duvet','box',[x,8.9,.665],[.89,.60,.025],['.48 .60 .57 1','.68 .57 .46 1','.53 .61 .70 1'][idx])
        for side in (-1,1):fixed(f'bed_{idx}_pillow_{side}','box',[x+side*.43,9.78,.70],[.34,.23,.06],'.92 .90 .83 1')
        fixed(f'wardrobe_{idx}','box',[x0+.38,9.05,.95],[.29,.72,.85],'.62 .49 .34 1')
        fixed(f'wardrobe_{idx}_plinth','box',[x0+.38,9.05,.05],[.26,.69,.05],'.40 .30 .21 1')
        for dy in (-.18,.18):
            fixed(f'wardrobe_{idx}_door_{dy}','box',[x0+.674,9.05+dy,.95],[.004,.175,.82],'.68 .54 .38 1',contype='0',conaffinity='0')
            fixed(f'wardrobe_{idx}_handle_{dy}','box',[x0+.682,9.05+dy-.14,.98],[.006,.012,.09],'.25 .22 .18 1',contype='0',conaffinity='0')
        fixed(f'bedside_{idx}','box',[x+1.27,9.6,.32],[.25,.29,.32],'.63 .48 .33 1')
        # 床头台灯（纯装饰，不参与碰撞与导航）。
        fixed(f'bedside_lamp_{idx}_base','cylinder',[x+1.27,9.6,.655],[.05,.015],'.35 .30 .26 1',contype='0',conaffinity='0')
        fixed(f'bedside_lamp_{idx}_stem','cylinder',[x+1.27,9.6,.85],[.008,.18],'.35 .30 .26 1',contype='0',conaffinity='0')
        fixed(f'bedside_lamp_{idx}_shade','cylinder',[x+1.27,9.6,1.07],[.07,.07],'.90 .84 .68 1',contype='0',conaffinity='0')
        # 靠东墙斗柜：卧室的真实收纳面，也是水杯的归位台面(面板即 chore_*_storage)。
        # 斗柜顶 0.76m：机械臂抬臂后被动左肘扫掠带在 0.79–0.84m，柜顶低于该带才不会在对准阶段卡死 IK。
        dx_ = x1-.275
        fixed(f'bed_{"ab"[idx]}_dresser','box',[dx_,6.15,.42],[.215,.44,.34],'.63 .49 .35 1')
        fixed(f'bed_{"ab"[idx]}_dresser_kick','box',[dx_,6.15,.05],[.18,.42,.05],'.40 .30 .21 1')
        for dy3 in (-.28,0,.28):
            fixed(f'bed_{"ab"[idx]}_dresser_door_{dy3}','box',[dx_-.217,6.15+dy3,.55],[.004,.26,.19],'.68 .54 .38 1',contype='0',conaffinity='0')
            fixed(f'bed_{"ab"[idx]}_dresser_handle_{dy3}','box',[dx_-.224,6.15+dy3,.55],[.006,.10,.02],'.25 .22 .18 1',contype='0',conaffinity='0')
        # 取放托盘中心比柜面西缘东移 6cm(x1-.23)，左肘尖(x≤x1-.40)够不到托盘西缘。
        fixed(f'chore_bed_{"ab"[idx]}_storage','box',[x1-.23,5.90,.781],[.10,.10,.02],'.65 .51 .36 1')
        fixed(f'chore_bed_{"ab"[idx]}_tray','box',[x1-.23,6.42,.781],[.10,.10,.02],'.90 .87 .80 1')
        fixed(f'bedroom_desk_{idx}','box',[x1-.55,7.3,.73],[.43,.30,.025],'.62 .46 .30 1')
        for dx in (-.35,.35):fixed(f'bedroom_desk_leg_{idx}_{dx}','box',[x1-.55+dx,7.3,.35],[.025,.25,.35],'.34 .29 .23 1')
        # 书桌配椅，椅子推进桌下，不占通道。
        fixed(f'bedroom_chair_{idx}_seat','box',[x1-.55,6.98,.44],[.17,.17,.022],'.55 .40 .26 1')
        fixed(f'bedroom_chair_{idx}_back','box',[x1-.55,6.81,.70],[.17,.02,.26],'.55 .40 .26 1')
        for dx in (-.15,.15):fixed(f'bedroom_chair_{idx}_leg_{dx}','box',[x1-.55+dx,6.95,.21],[.022,.022,.21],'.38 .30 .22 1')
        fixed(f'bed_rug_{idx}','box',[x+1.02,8.55,.004],[.50,.42,.004],'.60 .52 .42 1',contype='0',conaffinity='0')
    # 台面 0.90m(柜体 0.86m)。杯位不放台面——0.85m 以上左臂对准轨迹会扫到台面前缘——改放 0.70m 厨房置物推车。
    fixed('kitchen_counter','box',[6.8,-3.7,.43],[1.05,.34,.43],'.63 .68 .65 1')
    fixed('kitchen_worktop','box',[6.8,-3.7,.88],[1.08,.37,.02],'.91 .89 .82 1')
    # 沿真实东墙的 L 形橱柜：水槽、龙头和灶台都靠墙布置，符合居家厨房习惯。
    fixed('kitchen_counter_east','box',[8.84,-.55,.46],[.30,1.00,.40],'.63 .68 .65 1')
    fixed('kitchen_counter_east_kick','box',[8.84,-.55,.05],[.26,.96,.05],'.45 .50 .48 1')
    fixed('kitchen_worktop_east','box',[8.81,-.55,.88],[.33,1.03,.02],'.91 .89 .82 1')
    fixed('kitchen_backsplash','box',[9.128,-.55,1.15],[.006,1.03,.21],'.85 .87 .84 1',contype='0',conaffinity='0')
    fixed('kitchen_upper_cabinet','box',[8.86,-.55,1.62],[.28,.98,.26],'.78 .82 .80 1',contype='0',conaffinity='0')
    fixed('kitchen_upper_seam','box',[8.86,-.55,1.62],[.282,.006,.26],'.60 .64 .62 1',contype='0',conaffinity='0')
    fixed('kitchen_upper_rail','box',[8.85,-.55,1.346],[.26,.97,.012],'.68 .72 .70 1',contype='0',conaffinity='0')
    fixed('kitchen_sink','box',[8.81,-.30,.893],[.20,.22,.007],'.35 .44 .47 1')
    fixed('kitchen_tap','cylinder',[9.06,-.30,.98],[.015,.08],'.57 .65 .67 1')
    fixed('kitchen_tap_spout','cylinder',[8.98,-.30,1.04],[.011,.085],'.57 .65 .67 1',euler='0 1.5707963 0',contype='0',conaffinity='0')
    for hi,y in enumerate((-0.95,-1.35)):
        fixed(f'kitchen_hob_{hi}','cylinder',[8.81,y,.906],[.17,.006],'.14 .18 .19 1')
    # 北墙置物推车：厨房杯位的收放面(杯位托盘即支撑面契约 chore_kitchen_storage)。
    # 靠北墙存放，避开客卫门(x 9.2, y .5-1.9)前的通道与客厅开口(x 6.1-7.3)。
    # 杯位托盘只比杯子略大：对准瞬态贴着杯底高度扫过，整块宽台面会被扫到；
    # 托盘把杯顶到 .74，瞬态从 .70 层板上方 3.7cm 掠过。
    fixed('kitchen_trolley_deck','box',[7.70,2.10,.69],[.40,.27,.01],'.65 .51 .36 1')
    fixed('chore_kitchen_storage','box',[7.58,2.25,.72],[.12,.12,.02],'.65 .51 .36 1')
    fixed('kitchen_trolley_tray','box',[7.58,1.95,.72],[.12,.12,.02],'.90 .87 .80 1')
    fixed('kitchen_trolley_body','box',[7.71,2.10,.36],[.37,.26,.32],'.55 .43 .30 1')
    fixed('kitchen_trolley_kick','box',[7.71,2.10,.02],[.35,.24,.02],'.38 .30 .22 1')
    fixed('kitchen_trolley_shelf','box',[7.71,2.10,.36],[.36,.25,.012],'.62 .50 .35 1',contype='0',conaffinity='0')
    fixed('kitchen_trolley_handle','cylinder',[7.15,2.10,.78],[.012,.24],'.57 .65 .67 1',euler='0 1.5707963 0',contype='0',conaffinity='0')
    # 冰箱靠北墙独立摆放，带门缝、拉手和底座。
    fixed('kitchen_fridge','box',[5.5,2.42,.94],[.35,.34,.86],'.78 .82 .83 1')
    fixed('kitchen_fridge_plinth','box',[5.5,2.42,.04],[.33,.32,.04],'.30 .33 .34 1')
    fixed('kitchen_fridge_seam','box',[5.5,2.075,1.22],[.33,.004,.008],'.55 .60 .61 1',contype='0',conaffinity='0')
    fixed('kitchen_fridge_handle_top','box',[5.22,2.06,1.38],[.018,.014,.20],'.45 .50 .51 1',contype='0',conaffinity='0')
    fixed('kitchen_fridge_handle_bottom','box',[5.22,2.06,.72],[.018,.014,.32],'.45 .50 .51 1',contype='0',conaffinity='0')
    # 西北角高身食品柜。
    fixed('kitchen_pantry','box',[4.75,2.56,.95],[.28,.22,.85],'.60 .50 .38 1')
    fixed('kitchen_pantry_plinth','box',[4.75,2.56,.05],[.25,.19,.05],'.40 .30 .21 1')
    fixed('kitchen_pantry_top','box',[4.75,2.56,1.815],[.30,.24,.015],'.65 .54 .41 1')
    for dy in (-.14,.14):
        fixed(f'kitchen_pantry_door_{dy}','box',[4.75+dy,2.343,.90],[.135,.004,.78],'.64 .54 .41 1',contype='0',conaffinity='0')
    # 南侧备餐台面上的小道具（纯装饰）。
    fixed('kitchen_board','box',[6.35,-3.72,.909],[.13,.19,.009],'.78 .62 .42 1',contype='0',conaffinity='0')
    fixed('kitchen_kettle','cylinder',[7.45,-3.68,.965],[.055,.065],'.75 .76 .77 1',contype='0',conaffinity='0')
    fixed('kitchen_kettle_knob','sphere',[7.45,-3.68,1.045],[.014],'.45 .50 .51 1',contype='0',conaffinity='0')
    # 壶嘴与提梁，让水壶一眼可辨。
    fixed('kitchen_kettle_spout','cylinder',[7.528,-3.68,1.008],[.0065,.034],'.75 .76 .77 1',euler='0 0.85 0',contype='0',conaffinity='0')
    fixed('kitchen_kettle_handle_l','cylinder',[7.45,-3.636,1.032],[.0042,.032],'.75 .76 .77 1',contype='0',conaffinity='0')
    fixed('kitchen_kettle_handle_r','cylinder',[7.45,-3.724,1.002],[.0042,.032],'.75 .76 .77 1',contype='0',conaffinity='0')
    fixed('kitchen_kettle_handle_bar','cylinder',[7.45,-3.68,1.062],[.0042,.048],'.75 .76 .77 1',euler='1.5707963 0 0',contype='0',conaffinity='0')
    # 两卫按干湿分区重排：洗手台贴东墙(台上盆+漱口杯面板 chore_*_storage)，
    # 马桶沿东墙居中，淋浴西移让开入门动线——原布局洗手台骑在隔断墙上且越出北墙。
    for idx,(vy,ty,sx,sy,cs,cd) in enumerate(((-3.2,-1.15,11.6,-1.3,-3.60,-2.78),(2.22,0.75,11.3,2.2,1.90,2.02))):
        # 洗手柜顶 0.76m、杯位 0.80m：与卧室斗柜一致。杯位 0.84m 时躯干 IK 前伸会让
        # 左指 mesh 卷进躯干 7-10mm（对准阶段自碰撞），0.80m 实测无接触。
        fixed(f'bath_{idx}_vanity','box',[13.37,vy,.42],[.22,.52,.34],'.74 .80 .78 1')
        fixed(f'bath_{idx}_vanity_kick','box',[13.40,vy,.05],[.18,.48,.05],'.45 .52 .50 1')
        for dy in (-.17,.17):
            fixed(f'bath_{idx}_vanity_door_{dy}','box',[13.146,vy+dy,.42],[.004,.16,.31],'.80 .86 .84 1',contype='0',conaffinity='0')
            fixed(f'bath_{idx}_vanity_handle_{dy}','box',[13.138,vy+dy-.10,.57],[.006,.012,.05],'.30 .36 .36 1',contype='0',conaffinity='0')
        fixed(f"chore_bath_{'ab'[idx]}_storage",'box',[13.30,cd,.781],[.12,.12,.02],'.91 .89 .82 1')
        fixed(f"chore_bath_{'ab'[idx]}_tray",'box',[13.30,cs,.781],[.12,.12,.02],'.90 .87 .80 1')
        fixed(f'bath_{idx}_basin','ellipsoid',[13.36,vy+.12,.86],[.20,.18,.06],'.94 .95 .90 1')
        fixed(f'bath_{idx}_faucet_base','cylinder',[13.53,vy+.12,.88],[.015,.08],'.57 .65 .67 1',contype='0',conaffinity='0')
        fixed(f'bath_{idx}_faucet_spout','cylinder',[13.46,vy+.12,.955],[.011,.07],'.57 .65 .67 1',euler='0 1.5707963 0',contype='0',conaffinity='0')
        fixed(f'bath_{idx}_mirror_frame','box',[13.586,vy,1.45],[.006,.40,.40],'.55 .44 .33 1',contype='0',conaffinity='0')
        fixed(f'bath_{idx}_mirror','box',[13.577,vy,1.45],[.004,.37,.37],'.82 .88 .90 1',contype='0',conaffinity='0')
        # 落地式马桶：底座 + 靠东墙水箱连体，消除悬空观感。
        fixed(f'bath_{idx}_toilet_pedestal','box',[12.92,ty,.11],[.13,.16,.11],'.90 .91 .87 1')
        fixed(f'bath_{idx}_toilet_bowl','ellipsoid',[13.06,ty+.02,.30],[.27,.24,.14],'.94 .95 .90 1')
        fixed(f'bath_{idx}_toilet_seat','ellipsoid',[13.06,ty+.02,.455],[.21,.27,.035],'.96 .97 .93 1')
        fixed(f'bath_{idx}_toilet_tank','box',[13.49,ty,.58],[.10,.25,.30],'.94 .95 .90 1')
        fixed(f'bath_{idx}_toilet_button','box',[13.49,ty,.892],[.05,.06,.012],'.80 .82 .80 1',contype='0',conaffinity='0')
        # 淋浴：立柱落地 + 横臂花洒，配两面挡水玻璃。
        fixed(f'bath_{idx}_shower_tray','box',[sx,sy,.025],[.52,.34,.025],'.90 .93 .91 1')
        fixed(f'bath_{idx}_shower_drain','cylinder',[sx,sy,.052],[.028,.004],'.40 .46 .47 1',contype='0',conaffinity='0')
        fixed(f'bath_{idx}_shower_pipe','cylinder',[sx-.38,sy+.22,.95],[.016,.93],'.58 .68 .70 1')
        fixed(f'bath_{idx}_shower_arm','cylinder',[sx-.30,sy+.22,1.865],[.009,.08],'.58 .68 .70 1',euler='0 1.5707963 0')
        fixed(f'bath_{idx}_shower_head','ellipsoid',[sx-.22,sy+.22,1.83],[.10,.10,.02],'.58 .68 .70 1')
        fixed(f'bath_{idx}_shower_glass_s','box',[sx,sy-.355,.97],[.52,.012,.90],'.75 .88 .90 .22',contype='0',conaffinity='0')
        fixed(f'bath_{idx}_shower_glass_w','box',[sx-.518,sy-.01,.97],[.012,.34,.90],'.75 .88 .90 .22',contype='0',conaffinity='0')
        # 毛巾杆挂在各自隔墙上。
        towel_y = -.752 if idx == 0 else 2.788
        fixed(f'bath_{idx}_towel','box',[10.6,towel_y,.80],[.20,.012,.14],'.66 .74 .72 1',contype='0',conaffinity='0')
        fixed(f'bath_{idx}_towel_bar','cylinder',[10.6,towel_y+(.012 if idx==0 else -.012),.92],[.008,.22],'.70 .74 .75 1',euler='0 1.5707963 0',contype='0',conaffinity='0')
    # 书房靠西墙书柜，办公/打印区由主场景统一配置。
    fixed('study_bookcase','box',[8.38,9.3,.85],[.25,.85,.85],'.55 .43 .30 1')
    for row in range(3):
        for col in range(7):
            fixed(f'study_book_{row}_{col}','box',[8.65,8.65+col*.19,.35+row*.48],[.06,.065,.18],['.37 .52 .53 1','.65 .42 .30 1','.65 .60 .44 1'][col%3],contype='0',conaffinity='0')
    # 门边条案：书房南墙进门西侧的第二收纳面，书房水杯的归位托盘(chore_bed_c_storage)。
    # 书房进深大，书桌到东墙搬运动线 ~2.9m 超出摩擦夹取包络(实测 ~25s 滑落)；
    # 门边条案把搬运缩到 ~1.5m。杯位托盘只比杯子略大：左前臂对准瞬态贴着杯底高度扫过，宽面板会被扫到。
    fixed('chore_bed_c_tray','box',[10.55,7.66,.776],[.12,.12,.02],'.90 .87 .80 1')
    fixed('chore_bed_c_storage','box',[9.50,5.35,.851],[.12,.12,.02],'.65 .51 .36 1')
    fixed('study_console_leg_w','box',[9.28,5.33,.415],[.05,.20,.415],'.55 .43 .30 1')
    fixed('study_console_leg_e','box',[9.72,5.33,.415],[.05,.20,.415],'.55 .43 .30 1')
    fixed('study_console_book_a','box',[9.28,5.33,.855],[.045,.12,.025],'.37 .52 .53 1',contype='0',conaffinity='0')
    fixed('study_console_book_b','box',[9.28,5.33,.905],[.045,.12,.025],'.65 .42 .30 1',contype='0',conaffinity='0')
    # 书桌前的办公转椅，与书桌间留出抽椅空间。
    fixed('study_office_chair_seat','box',[11.0,6.85,.46],[.19,.19,.022],'.38 .42 .48 1')
    fixed('study_office_chair_back','box',[11.0,7.04,.72],[.19,.02,.26],'.38 .42 .48 1')
    for dx in (-.15,.15):
        fixed(f'study_office_chair_leg_{dx}','box',[11.0+dx,6.83,.21],[.022,.022,.21],'.30 .33 .38 1')
    # 洗衣机背靠东端实墙，前门朝西侧通道；背部到墙面留 6 cm 模型间隙。
    # 整组机身和面板统一旋转，避免只改滚筒门、未改控制面板的伪转向。
    def washer(name, typ, pos, size, color, **kwargs):
        x, y, z = pos
        oriented = [3.95 - (y + 3.53), -3.50 + (x - 3.55), z]
        old_euler = kwargs.pop('euler', None)
        kwargs['quat'] = '.5 .5 .5 .5' if old_euler else '.7071067812 0 0 .7071067812'
        fixed(name, typ, oriented, size, color, **kwargs)

    washer('balcony_washer','box',[3.55,-3.53,.45],[.34,.33,.45],'.89 .91 .88 1')
    washer('balcony_washer_door','cylinder',[3.55,-3.19,.46],[.22,.018],'.30 .40 .43 1',euler='1.5707963 0 0',contype='0',conaffinity='0')
    # 滚筒门圈、玻璃、把手、洗涤剂抽屉与控制面板，让家电外观可辨认。
    visual = dict(contype='0', conaffinity='0')
    washer('balcony_washer_lid','box',[3.55,-3.53,.914],[.35,.34,.014],'.94 .95 .92 1',**visual)
    washer('balcony_washer_rim','cylinder',[3.55,-3.177,.46],[.245,.012],'.64 .70 .72 1',euler='1.5707963 0 0',**visual)
    washer('balcony_washer_glass','cylinder',[3.55,-3.158,.46],[.202,.008],'.16 .27 .31 1',euler='1.5707963 0 0',**visual)
    washer('balcony_washer_handle','box',[3.73,-3.14,.46],[.018,.02,.055],'.72 .77 .77 1',**visual)
    washer('balcony_washer_drawer','box',[3.34,-3.187,.78],[.105,.013,.042],'.77 .82 .82 1',**visual)
    washer('balcony_washer_display','box',[3.72,-3.187,.78],[.105,.013,.042],'.14 .25 .28 1',**visual)
    washer('balcony_washer_dial','cylinder',[3.54,-3.165,.78],[.032,.018],'.63 .69 .70 1',euler='1.5707963 0 0',**visual)
    # 晾晒沿外侧栏杆单独分区，避开洗衣机开门、蹲下取衣和端筐站立的位置。
    def drying(name, typ, pos, size, color, **kwargs):
        fixed(name, typ, [pos[0]-1.6, pos[1]-.15, pos[2]+.15], size, color, **kwargs)
    drying('balcony_drying_mount','box',[3.1,-3.80,2.38],[.86,.08,.035],'.87 .89 .86 1',**visual)
    for x in (2.35,3.85):
        drying(f'balcony_drying_drop_{x}','cylinder',[x,-3.80,2.25],[.009,.125],'.53 .63 .65 1',**visual)
    drying('balcony_drying_rail','cylinder',[3.1,-3.80,2.10],[.018,.85],'.65 .70 .70 1',euler='0 1.5707963 0',**visual)
    from math import atan2, hypot
    for i,x in enumerate((2.5,3.1,3.7)):
        def hanger_segment(part, a, b):
            dx,dz=b[0]-a[0],b[1]-a[1]
            drying(f'balcony_hanger_{i}_{part}','capsule',[(a[0]+b[0])/2,-3.80,(a[1]+b[1])/2],[.006,hypot(dx,dz)/2],'.67 .52 .35 1',euler=f'0 {atan2(dx,dz)} 0',**visual)
        hanger_segment('hook',(x,2.13),(x,2.01))
        hanger_segment('left',(x,2.01),(x-.22,1.86))
        hanger_segment('right',(x,2.01),(x+.22,1.86))
        hanger_segment('base',(x-.22,1.86),(x+.22,1.86))
    drying('balcony_shirt_body','box',[2.5,-3.79,1.58],[.16,.018,.24],'.43 .65 .72 1',**visual)
    for side in (-1,1):
        drying(f'balcony_shirt_sleeve_{side}','box',[2.5+side*.20,-3.79,1.76],[.10,.018,.075],'.43 .65 .72 1',euler=f'0 {side*.55} 0',**visual)
    drying('balcony_shirt_collar','box',[2.5,-3.766,1.80],[.047,.004,.02],'.84 .88 .86 1',**visual)
    drying('balcony_towel','box',[3.1,-3.79,1.57],[.19,.022,.29],'.88 .80 .62 1',**visual)
    for z in (1.32,1.35):
        drying(f'balcony_towel_stripe_{z}','box',[3.1,-3.764,z],[.19,.003,.008],'.64 .63 .49 1',**visual)
    drying('balcony_trousers_waist','box',[3.7,-3.79,1.82],[.17,.02,.04],'.37 .45 .55 1',**visual)
    for side in (-1,1):
        drying(f'balcony_trousers_leg_{side}','box',[3.7+side*.09,-3.79,1.55],[.073,.02,.24],'.37 .45 .55 1',**visual)
    chores=[]
    labels=['餐具杯','主卫漱口杯','客卫漱口杯','主卧水杯','次卧水杯','书房水杯']
    # 六个杯位回归真实家具：源点在台面/洗手台/斗柜/书桌，终点在厨房沥水垫、
    # 洗手台面板、卧室斗柜与书房条案(支撑面 geom 名 chore_<room>_storage，物理可接触)。
    # base/destBase 是 +x 向抓取站位(杯位西移 0.8m)，坐标已按导航半径 0.48m 校验离家具间距。
    spots={
        'kitchen':dict(source=[7.58,1.95,.74],base=[6.78,1.90],target=[7.58,2.25,.74],destBase=[6.78,2.20]),
        # 浴室站位比洗手台前沿远 0.55m：太近会让躯干 IK 前伸，左指 mesh 卷进躯干 7-10mm。
        'bath_a':dict(source=[13.30,-3.60,.80],base=[12.60,-3.65],target=[13.30,-2.78,.80],destBase=[12.60,-2.83]),
        'bath_b':dict(source=[13.30,1.90,.80],base=[12.60,1.85],target=[13.30,2.02,.80],destBase=[12.60,1.97]),
        'bed_a':dict(source=[2.27,6.42,.80],base=[1.41,6.37],target=[2.27,5.90,.80],destBase=[1.41,5.85]),
        'bed_b':dict(source=[7.77,6.42,.80],base=[6.91,6.37],target=[7.77,5.90,.80],destBase=[6.91,5.85]),
        'bed_c':dict(source=[10.55,7.66,.796],base=[9.75,7.61],target=[9.50,5.35,.87],destBase=[9.55,6.15,-1.5707963]),
    }
    for room,label in zip(rooms[1:7],labels):
        spot=spots[room['id']]
        chores.append({'name':'chore_'+room['id'],'label':label,'kind':'cup','area':room['id'],'room':room['id'],
                       'pos':spot['source'],'target':spot['target'],'base':spot['base'],'destBase':spot['destBase'],
                       'size':[.025,.045],'color':'.28 .60 .63 1'})
    doors=[{'center':[-3.05,3.925],'width':1.15},{'center':[-.2,-2.8],'width':4.8},{'center':[3.65,2.85],'width':1.2},{'center':[6.7,2.85],'width':1.2},
           *[{'center':[x,5],'width':1.4} for x in (-.25,5.25,10.8)],
           *[{'center':[9.2,y],'width':1.4} for y in (-2.3,1.2)],{'center':[4.4,1.3],'width':1.4}]
    return {'bounds':[-2.9,13.5,-4.1,10.4],'area':244.02,'rooms':rooms,'chores':chores,
            'hall':{'name':'走廊','bounds':[-3,13.6,2.85,5]},'doors':doors}
