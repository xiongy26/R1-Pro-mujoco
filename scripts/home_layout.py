"""Two bedrooms, study, living room, kitchen, two bathrooms and balcony, in metres."""
def build_layout(fixed):
    rooms = [
        {'id':'living','name':'客厅','bounds':[-3,4.4,-2.8,2.8],'visit':[-.65,.4,0],'use':'会客休闲、沙发收纳与地面清扫'},
        {'id':'kitchen','name':'厨房','bounds':[4.4,9.2,-4.2,2.8],'visit':[6,-.8,0],'use':'餐具递送与台面整理的工作空间'},
        {'id':'bath_a','name':'主卫','bounds':[9.2,13.6,-4.2,-.7],'visit':[10.1,-2.3,0],'use':'卫浴巡检与清洁用品递送的工作空间'},
        {'id':'bath_b','name':'客卫','bounds':[9.2,13.6,-.7,2.8],'visit':[10.1,1.2,0],'use':'卫浴巡检与清洁用品递送的工作空间'},
        {'id':'bed_a','name':'主卧','bounds':[-3,2.5,5,10.5],'visit':[-.25,6,0],'use':'床边递送与卧室收纳的工作空间'},
        {'id':'bed_b','name':'次卧','bounds':[2.5,8,5,10.5],'visit':[5.25,6,0],'use':'衣物收纳与床边服务的工作空间'},
        {'id':'bed_c','name':'书房','bounds':[8,13.6,5,10.5],'visit':[10.8,6,0],'use':'阅读办公、3D 打印与桌面分类收纳'},
    ]
    rooms.append({'id':'balcony','name':'生活阳台','bounds':[-3,4.4,-4.2,-2.8],'visit':[1.45,-3.45,0],'use':'洗衣晾晒、绿植养护与清洁工具收纳'})
    colors=['.74 .64 .50 1','.77 .78 .73 1','.73 .80 .81 1','.76 .82 .82 1','.70 .60 .48 1','.76 .65 .53 1','.72 .63 .52 1','.78 .82 .80 1']
    for room,color in zip(rooms,colors):
        x0,x1,y0,y1=room['bounds']
        fixed('room_floor_'+room['id'],'box',[(x0+x1)/2,(y0+y1)/2,.001],[(x1-x0)/2,(y1-y0)/2,.001],color,contype='0',conaffinity='0')
    fixed('hall_floor','box',[5.3,3.925,.002],[8.3,1.075,.002],'.87 .83 .74 1',contype='0',conaffinity='0')
    # 走廊鞋柜与长条地毯，避免走廊空旷。
    fixed('hall_shoe_cabinet','box',[7.6,4.70,.35],[.55,.18,.25],'.58 .46 .32 1')
    fixed('hall_shoe_cabinet_top','box',[7.6,4.70,.615],[.58,.20,.015],'.62 .50 .35 1')
    fixed('hall_shoe_cabinet_kick','box',[7.6,4.70,.05],[.51,.15,.05],'.38 .30 .22 1')
    for dx in (-.37,0,.37):
        fixed(f'hall_shoe_door_{dx}','box',[7.6+dx,4.516,.35],[.17,.004,.24],'.62 .50 .35 1',contype='0',conaffinity='0')
    fixed('hall_runner','box',[5.3,3.9,.004],[2.6,.70,.004],'.62 .56 .46 1',contype='0',conaffinity='0')
    # Cutaway wall height preserves the view; door openings have physical clearance.
    def wall(name,axis,coordinate,start,end,gaps=()):
        cursor=start
        for i,(lo,hi) in enumerate([*sorted(gaps),(end,end)]):
            if lo>cursor:
                pos=[coordinate,(cursor+lo)/2,.55] if axis=='x' else [(cursor+lo)/2,coordinate,.55]
                size=[.06,(lo-cursor)/2,.55] if axis=='x' else [(lo-cursor)/2,.06,.55]
                fixed('house_wall_'+name+'_'+str(i),'box',pos,size,'.90 .88 .82 1')
            cursor=hi
    wall('left','x',-3.05,-4.25,10.55)
    wall('right','x',13.65,-4.25,10.55)
    wall('back','y',10.55,-3.05,13.65)
    # Entrance side is cut away for the dollhouse view.
    wall('living_hall','y',2.85,-3,13.6,[(3.05,4.25),(6.1,7.3)])
    wall('bedroom_hall','y',5,-3,13.6,[(-.95,.45),(4.55,5.95),(10.1,11.5)])
    wall('bedroom_ab','x',2.5,5,10.5)
    wall('bedroom_bc','x',8,5,10.5)
    wall('kitchen','x',4.4,-4.2,2.85,[(.7,1.9)])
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
        fixed(f'bedroom_desk_{idx}','box',[x1-.55,7.3,.73],[.43,.30,.025],'.62 .46 .30 1')
        for dx in (-.35,.35):fixed(f'bedroom_desk_leg_{idx}_{dx}','box',[x1-.55+dx,7.3,.35],[.025,.25,.35],'.34 .29 .23 1')
        # 书桌配椅，椅子推进桌下，不占通道。
        fixed(f'bedroom_chair_{idx}_seat','box',[x1-.55,6.98,.44],[.17,.17,.022],'.55 .40 .26 1')
        fixed(f'bedroom_chair_{idx}_back','box',[x1-.55,6.81,.70],[.17,.02,.26],'.55 .40 .26 1')
        for dx in (-.15,.15):fixed(f'bedroom_chair_{idx}_leg_{dx}','box',[x1-.55+dx,6.95,.21],[.022,.022,.21],'.38 .30 .22 1')
        fixed(f'bed_rug_{idx}','box',[x+1.02,8.55,.004],[.50,.42,.004],'.60 .52 .42 1',contype='0',conaffinity='0')
    fixed('kitchen_counter','box',[6.8,-3.7,.45],[1.05,.34,.45],'.63 .68 .65 1')
    fixed('kitchen_worktop','box',[6.8,-3.7,.92],[1.08,.37,.02],'.91 .89 .82 1')
    # 沿真实东墙的 L 形橱柜：水槽、龙头和灶台都靠墙布置，符合居家厨房习惯。
    fixed('kitchen_counter_east','box',[8.84,-.55,.50],[.30,1.00,.40],'.63 .68 .65 1')
    fixed('kitchen_counter_east_kick','box',[8.84,-.55,.05],[.26,.96,.05],'.45 .50 .48 1')
    fixed('kitchen_worktop_east','box',[8.81,-.55,.92],[.33,1.03,.02],'.91 .89 .82 1')
    fixed('kitchen_backsplash','box',[9.128,-.55,1.15],[.006,1.03,.21],'.85 .87 .84 1',contype='0',conaffinity='0')
    fixed('kitchen_upper_cabinet','box',[8.86,-.55,1.62],[.28,.98,.26],'.78 .82 .80 1',contype='0',conaffinity='0')
    fixed('kitchen_upper_seam','box',[8.86,-.55,1.62],[.282,.006,.26],'.60 .64 .62 1',contype='0',conaffinity='0')
    fixed('kitchen_upper_rail','box',[8.85,-.55,1.346],[.26,.97,.012],'.68 .72 .70 1',contype='0',conaffinity='0')
    fixed('kitchen_sink','box',[8.81,-.30,.928],[.20,.22,.014],'.35 .44 .47 1')
    fixed('kitchen_tap','cylinder',[9.06,-.30,1.02],[.015,.08],'.57 .65 .67 1')
    fixed('kitchen_tap_spout','cylinder',[8.98,-.30,1.08],[.011,.085],'.57 .65 .67 1',euler='0 1.5707963 0',contype='0',conaffinity='0')
    for hi,y in enumerate((-0.95,-1.35)):
        fixed(f'kitchen_hob_{hi}','cylinder',[8.81,y,.928],[.17,.006],'.14 .18 .19 1')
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
    fixed('kitchen_board','box',[6.35,-3.72,.949],[.13,.19,.009],'.78 .62 .42 1',contype='0',conaffinity='0')
    fixed('kitchen_kettle','cylinder',[7.45,-3.68,1.005],[.055,.065],'.75 .76 .77 1',contype='0',conaffinity='0')
    fixed('kitchen_kettle_knob','sphere',[7.45,-3.68,1.085],[.014],'.45 .50 .51 1',contype='0',conaffinity='0')
    # 壶嘴与提梁，让水壶一眼可辨。
    fixed('kitchen_kettle_spout','cylinder',[7.528,-3.68,1.048],[.0065,.034],'.75 .76 .77 1',euler='0 0.85 0',contype='0',conaffinity='0')
    fixed('kitchen_kettle_handle_l','cylinder',[7.45,-3.636,1.072],[.0042,.032],'.75 .76 .77 1',contype='0',conaffinity='0')
    fixed('kitchen_kettle_handle_r','cylinder',[7.45,-3.724,1.072],[.0042,.032],'.75 .76 .77 1',contype='0',conaffinity='0')
    fixed('kitchen_kettle_handle_bar','cylinder',[7.45,-3.68,1.102],[.0042,.048],'.75 .76 .77 1',euler='1.5707963 0 0',contype='0',conaffinity='0')
    for idx,cy in enumerate((-2.45,1.05)):
        fixed(f'bath_{idx}_vanity','box',[13.28,cy+.7,.45],[.31,.33,.35],'.74 .80 .78 1')
        fixed(f'bath_{idx}_vanity_kick','box',[13.28,cy+.7,.05],[.27,.29,.05],'.45 .52 .50 1')
        for dy in (-.16,.16):
            fixed(f'bath_{idx}_vanity_door_{dy}','box',[12.966,cy+.7+dy,.45],[.004,.155,.33],'.80 .86 .84 1',contype='0',conaffinity='0')
            fixed(f'bath_{idx}_vanity_handle_{dy}','box',[12.958,cy+.7+dy-.12,.60],[.006,.012,.05],'.30 .36 .36 1',contype='0',conaffinity='0')
        fixed(f'bath_{idx}_basin','ellipsoid',[13.26,cy+.7,.88],[.29,.30,.08],'.94 .95 .90 1')
        fixed(f'bath_{idx}_faucet_base','cylinder',[13.56,cy+.7,.89],[.015,.09],'.57 .65 .67 1',contype='0',conaffinity='0')
        fixed(f'bath_{idx}_faucet_spout','cylinder',[13.48,cy+.7,.985],[.011,.08],'.57 .65 .67 1',euler='0 1.5707963 0',contype='0',conaffinity='0')
        fixed(f'bath_{idx}_mirror_frame','box',[13.586,cy+.7,1.45],[.006,.40,.40],'.55 .44 .33 1',contype='0',conaffinity='0')
        fixed(f'bath_{idx}_mirror','box',[13.577,cy+.7,1.45],[.004,.37,.37],'.82 .88 .90 1',contype='0',conaffinity='0')
        # 落地式马桶：底座 + 靠墙水箱连体，消除悬空观感。
        fixed(f'bath_{idx}_toilet_pedestal','box',[12.92,cy-.6,.11],[.13,.16,.11],'.90 .91 .87 1')
        fixed(f'bath_{idx}_toilet_bowl','ellipsoid',[13.06,cy-.58,.30],[.27,.24,.14],'.94 .95 .90 1')
        fixed(f'bath_{idx}_toilet_seat','ellipsoid',[13.06,cy-.58,.455],[.21,.27,.035],'.96 .97 .93 1')
        fixed(f'bath_{idx}_toilet_tank','box',[13.49,cy-.6,.58],[.10,.25,.30],'.94 .95 .90 1')
        fixed(f'bath_{idx}_toilet_button','box',[13.49,cy-.6,.892],[.05,.06,.012],'.80 .82 .80 1',contype='0',conaffinity='0')
        # 毛巾杆挂在各自北墙。
        towel_y = -.752 if idx == 0 else 2.788
        fixed(f'bath_{idx}_towel','box',[10.6,towel_y,.80],[.20,.012,.14],'.66 .74 .72 1',contype='0',conaffinity='0')
        fixed(f'bath_{idx}_towel_bar','cylinder',[10.6,towel_y+(.012 if idx==0 else -.012),.92],[.008,.22],'.70 .74 .75 1',euler='0 1.5707963 0',contype='0',conaffinity='0')
    for idx,cy in enumerate((-1.3,2.2)):
        fixed(f'bath_{idx}_shower_tray','box',[11.9,cy,.025],[.52,.34,.025],'.90 .93 .91 1')
        fixed(f'bath_{idx}_shower_drain','cylinder',[11.9,cy,.052],[.028,.004],'.40 .46 .47 1',contype='0',conaffinity='0')
        # 立柱落地，加横臂和花洒头，配两面玻璃挡水板。
        fixed(f'bath_{idx}_shower_pipe','cylinder',[11.52,cy+.22,.95],[.016,.93],'.58 .68 .70 1')
        fixed(f'bath_{idx}_shower_arm','cylinder',[11.60,cy+.22,1.865],[.009,.08],'.58 .68 .70 1',euler='0 1.5707963 0')
        fixed(f'bath_{idx}_shower_head','ellipsoid',[11.68,cy+.22,1.83],[.10,.10,.02],'.58 .68 .70 1')
        fixed(f'bath_{idx}_shower_glass_s','box',[11.9,cy-.355,.97],[.52,.012,.90],'.75 .88 .90 .22',contype='0',conaffinity='0')
        fixed(f'bath_{idx}_shower_glass_w','box',[11.382,cy-.01,.97],[.012,.34,.90],'.75 .88 .90 .22',contype='0',conaffinity='0')
    # 书房靠西墙书柜，办公/打印区由主场景统一配置。
    fixed('study_bookcase','box',[8.38,9.3,.85],[.25,.85,.85],'.55 .43 .30 1')
    for row in range(3):
        for col in range(7):
            fixed(f'study_book_{row}_{col}','box',[8.65,8.65+col*.19,.35+row*.48],[.06,.065,.18],['.37 .52 .53 1','.65 .42 .30 1','.65 .60 .44 1'][col%3],contype='0',conaffinity='0')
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
    for room,label in zip(rooms[1:7],labels):
        x,y,_=room['visit']; source=[x+.9,y,.75]; target=[x+.9,y+.9,.75]
        if room['id'] == 'bed_c':
            x, y = 12.1, 8.9
            source, target = [13., y, .75], [13., y+.9, .75]
        cx=x+.9
        # 连体边柜：两块任务台面 + 中间衔接柜体，整体是一条完整的餐边柜，
        # 杯位坐标与台面高度保持不变（抓取计划依赖此契约）。
        for role,py in (('source',y),('storage',y+.9)):
            fixed(f"chore_{room['id']}_{role}",'box',[cx,py,.725],[.26,.28,.025],'.65 .51 .36 1')
            fixed(f"chore_{room['id']}_{role}_cabinet",'box',[cx,py,.40],[.24,.25,.30],'.63 .49 .35 1')
            fixed(f"chore_{room['id']}_{role}_kick",'box',[cx,py,.05],[.20,.21,.05],'.32 .26 .20 1')
            fixed(f"chore_{room['id']}_{role}_door",'box',[cx-.246,py,.40],[.004,.115,.28],'.68 .54 .38 1',contype='0',conaffinity='0')
            fixed(f"chore_{room['id']}_{role}_handle",'box',[cx-.253,py-.09,.55],[.006,.012,.05],'.25 .22 .18 1',contype='0',conaffinity='0')
        fixed(f"chore_{room['id']}_filler_cabinet",'box',[cx,y+.45,.40],[.24,.14,.30],'.63 .49 .35 1')
        fixed(f"chore_{room['id']}_filler_kick",'box',[cx,y+.45,.05],[.20,.10,.05],'.32 .26 .20 1')
        fixed(f"chore_{room['id']}_baserail",'box',[cx,y+.45,.106],[.24,.72,.006],'.48 .37 .26 1')
        room['use']+='；'+label+'归位'
        chores.append({'name':'chore_'+room['id'],'label':label,'kind':'cup','area':room['id'],'room':room['id'],
                       'pos':source,'target':target,'size':[.025,.045],'color':'.28 .60 .63 1'})
    doors=[{'center':[-.2,-2.8],'width':4.8},{'center':[3.65,2.85],'width':1.2},{'center':[6.7,2.85],'width':1.2},
           *[{'center':[x,5],'width':1.4} for x in (-.25,5.25,10.8)],
           *[{'center':[9.2,y],'width':1.4} for y in (-2.3,1.2)],{'center':[4.4,1.3],'width':1.2}]
    return {'bounds':[-2.9,13.5,-4.1,10.4],'area':244.02,'rooms':rooms,'chores':chores,
            'hall':{'name':'走廊','bounds':[-3,13.6,2.85,5]},'doors':doors}
