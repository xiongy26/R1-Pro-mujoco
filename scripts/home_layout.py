"""Three bedrooms, living room, kitchen and two bathrooms, in metres."""
def build_layout(fixed):
    rooms = [
        {'id':'living','name':'客厅','bounds':[-3,4.4,-2.8,2.8],'visit':[-.65,.4,0],'use':'双手清扫、杂物收纳与工具取放'},
        {'id':'kitchen','name':'厨房','bounds':[4.4,9.2,-4.2,2.8],'visit':[6,-.8,0],'use':'餐具递送与台面整理的工作空间'},
        {'id':'bath_a','name':'主卫','bounds':[9.2,13.6,-4.2,-.7],'visit':[10.1,-2.3,0],'use':'卫浴巡检与清洁用品递送的工作空间'},
        {'id':'bath_b','name':'客卫','bounds':[9.2,13.6,-.7,2.8],'visit':[10.1,1.2,0],'use':'卫浴巡检与清洁用品递送的工作空间'},
        {'id':'bed_a','name':'主卧','bounds':[-3,2.5,5,10.5],'visit':[-.25,6,0],'use':'床边递送与卧室收纳的工作空间'},
        {'id':'bed_b','name':'次卧','bounds':[2.5,8,5,10.5],'visit':[5.25,6,0],'use':'衣物收纳与床边服务的工作空间'},
        {'id':'bed_c','name':'客卧','bounds':[8,13.6,5,10.5],'visit':[10.8,6,0],'use':'书桌整理与物品递送的工作空间'},
    ]
    colors=['.74 .64 .50 1','.77 .78 .73 1','.73 .80 .81 1','.76 .82 .82 1','.70 .60 .48 1','.76 .65 .53 1','.72 .63 .52 1']
    for room,color in zip(rooms,colors):
        x0,x1,y0,y1=room['bounds']
        fixed('room_floor_'+room['id'],'box',[(x0+x1)/2,(y0+y1)/2,.001],[(x1-x0)/2,(y1-y0)/2,.001],color,contype='0',conaffinity='0')
    fixed('hall_floor','box',[5.3,3.925,.002],[8.3,1.075,.002],'.87 .83 .74 1',contype='0',conaffinity='0')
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
    for idx,room in enumerate(rooms[4:]):
        x0,x1,_,_=room['bounds'];x=(x0+x1)/2
        fixed(f'bed_{idx}_frame','box',[x,9.15,.24],[.94,.97,.20],'.48 .34 .24 1')
        fixed(f'bed_{idx}_mattress','box',[x,9.15,.54],[.90,.96,.10],'.88 .87 .81 1')
        fixed(f'bed_{idx}_headboard','box',[x,10.18,.63],[.96,.06,.43],'.55 .44 .33 1')
        fixed(f'bed_{idx}_duvet','box',[x,8.9,.665],[.89,.60,.025],['.48 .60 .57 1','.68 .57 .46 1','.53 .61 .70 1'][idx])
        for side in (-1,1):fixed(f'bed_{idx}_pillow_{side}','box',[x+side*.43,9.78,.70],[.34,.23,.06],'.92 .90 .83 1')
        fixed(f'wardrobe_{idx}','box',[x0+.35,9.05,.90],[.29,.72,.90],'.62 .49 .34 1')
        fixed(f'bedside_{idx}','box',[x+1.27,9.6,.32],[.25,.29,.32],'.63 .48 .33 1')
        fixed(f'bedroom_desk_{idx}','box',[x1-.55,7.3,.73],[.43,.30,.025],'.62 .46 .30 1')
        for dx in (-.35,.35):fixed(f'bedroom_desk_leg_{idx}_{dx}','box',[x1-.55+dx,7.3,.35],[.025,.25,.35],'.34 .29 .23 1')
    fixed('kitchen_counter','box',[6.8,-3.7,.45],[1.05,.34,.45],'.63 .68 .65 1')
    fixed('kitchen_worktop','box',[6.8,-3.7,.92],[1.08,.37,.02],'.91 .89 .82 1')
    fixed('kitchen_fridge','box',[5.05,-3.6,.90],[.35,.36,.90],'.73 .78 .78 1')
    fixed('kitchen_sink','box',[7.35,-3.7,.95],[.34,.25,.012],'.35 .44 .47 1')
    fixed('kitchen_tap','cylinder',[7.65,-3.42,1.06],[.018,.12],'.57 .65 .67 1')
    for x in (6.05,6.55):fixed('kitchen_hob_'+str(x),'cylinder',[x,-3.7,.953],[.17,.006],'.14 .18 .19 1')
    for idx,cy in enumerate((-2.45,1.05)):
        fixed(f'bath_{idx}_vanity','box',[13.1,cy+.7,.40],[.31,.33,.40],'.74 .80 .78 1')
        fixed(f'bath_{idx}_basin','ellipsoid',[13.08,cy+.7,.88],[.29,.30,.08],'.94 .95 .90 1')
        fixed(f'bath_{idx}_toilet_base','ellipsoid',[12.92,cy-.6,.23],[.23,.30,.23],'.94 .95 .90 1')
        fixed(f'bath_{idx}_toilet_seat','ellipsoid',[12.92,cy-.6,.505],[.25,.34,.045],'.94 .95 .90 1')
        fixed(f'bath_{idx}_toilet_tank','box',[13.28,cy-.6,.58],[.10,.25,.30],'.94 .95 .90 1')
    for idx,cy in enumerate((-1.3,2.2)):
        fixed(f'bath_{idx}_shower_tray','box',[11.9,cy,.025],[.52,.34,.025],'.90 .93 .91 1')
        fixed(f'bath_{idx}_shower_pipe','cylinder',[11.35,cy+.20,1.0],[.018,.88],'.58 .68 .70 1')
        fixed(f'bath_{idx}_shower_head','ellipsoid',[11.45,cy+.20,1.905],[.12,.09,.025],'.58 .68 .70 1')
    chores=[]
    labels=['餐具杯','主卫漱口杯','客卫漱口杯','主卧水杯','次卧水杯','客卧水杯']
    for room,label in zip(rooms[1:],labels):
        x,y,_=room['visit']; source=[x+.9,y,.75]; target=[x+.9,y+.9,.75]
        for role,point in [('source',source),('storage',target)]:
            fixed(f"chore_{room['id']}_{role}",'box',[point[0],point[1],.725],[.26,.28,.025],'.65 .51 .36 1')
            for dx in (-.20,.20):
                fixed(f"chore_{room['id']}_{role}_leg_{dx}",'box',[point[0]+dx,point[1],.35],[.025,.23,.35],'.43 .35 .26 1')
        room['use']=label+'归位：夹取、抬升、搬运、放稳'
        chores.append({'name':'chore_'+room['id'],'label':label,'kind':'cup','area':room['id'],'room':room['id'],
                       'pos':source,'target':target,'size':[.025,.045],'color':'.28 .60 .63 1'})
    doors=[{'center':[3.65,2.85],'width':1.2},{'center':[6.7,2.85],'width':1.2},
           *[{'center':[x,5],'width':1.4} for x in (-.25,5.25,10.8)],
           *[{'center':[9.2,y],'width':1.4} for y in (-2.3,1.2)],{'center':[4.4,1.3],'width':1.2}]
    return {'bounds':[-2.9,13.5,-4.1,10.4],'area':244.02,'rooms':rooms,'chores':chores,
            'hall':{'name':'走廊','bounds':[-3,13.6,2.85,5]},'doors':doors}
